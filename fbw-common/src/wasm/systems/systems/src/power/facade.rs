//! The compatibility facade (rewrite plan §3.6): wires spec → compile →
//! runtime into one high-level engine [`PowerGrid`] and implements the frozen
//! external surfaces against the new engine:
//!
//! * [`ElectricalBuses`] / [`ConsumePower`] / [`PowerConsumptionReport`],
//!   including the frozen `Ref<'_, Potential>` signatures (legacy
//!   [`crate::electrical::Potential`], not the new Copy [`Potential`]),
//! * inherent [`PowerGrid::potential_of`] (new Copy potential) and
//!   [`PowerGrid::materialized`] (legacy shape) for raw node queries,
//! * the `BUS_IS_POWERED` export distinction (semantic invariant 5): the
//!   trait-side [`ElectricalBuses::is_powered`] is origin-set based — exactly
//!   like the legacy engine — while [`PowerGrid::bus_is_powered_exported`]
//!   implements the exported LVar semantics (class raw > 0 V).
//!
//! # Materialization
//!
//! After every [`PowerGrid::evaluate`] each node's class potential is written
//! into a fixed-size `Vec<RefCell<crate::electrical::Potential>>` (one cell
//! per node, never reallocated). A class with no origins materializes as
//! `Potential::none()`; otherwise the materialized potential is built from
//! `Potential::new(origin, raw)` for the first origin and merged with the
//! remaining singletons — all singletons carry the identical class raw, so
//! the merge algebra's ±1 mV branch always applies and the union is
//! order-insensitive, reconstructing the class's origin set and raw exactly.
//!
//! # Consumption write paths
//!
//! Inside [`PowerGrid::evaluate`] the scheduled consumption region of the
//! compiled plan is the canonical consumption path: demands recorded by the
//! runtime land in the [`GraphState`] per-origin accumulators.
//! [`ConsumePower::consume_from_bus`] / [`ConsumePower::consume_from_input`]
//! are the M5 visitor-compatibility path used *between* evaluates (legacy
//! consumption visitors): they reproduce the legacy
//! `PotentialCollection::consume_from` arithmetic bit-for-bit (equal split
//! `power / origin_count` over the current class origin set, silently ignored
//! when the class has no origins) into a separate fixed accumulator.
//! [`PowerConsumptionReport::total_consumption_of`] reads the sum of both.
//! The external accumulator is cleared at the start of every evaluate —
//! exactly like legacy `pre_tick` clearing `consumption_per_origin`.
//!
//! # Construction-time validation
//!
//! [`PowerGrid::new`] **panics** with the compile errors when the spec does
//! not compile. Specs are static aircraft data; an invalid spec is a
//! programming error that must abort boot, mirroring the spec/compile
//! philosophy. The errors are `Display`-rich enough to diagnose from the
//! panic message.

use std::cell::{Ref, RefCell};
use std::collections::HashMap;

use uom::si::{electric_potential::volt, f64::*, power::watt};

use crate::electrical::{
    ElectricalElement, ElectricalElementIdentifier, Potential as LegacyPotential,
};
use crate::shared::{
    ConsumePower, ElectricalBusType, ElectricalBuses, PotentialOrigin, PowerConsumptionReport,
};
use crate::simulation::UpdateContext;

use super::compile::compile;
use super::ids::{GateSlot, NodeId};
use super::plan::CompiledPlan;
use super::potential::{OriginBitSet, Potential};
use super::runtime::{evaluate, Controller, GraphState, PowerTick, RuntimeTables};
use super::spec::{CircuitSpec, NodeKind};

/// Number of external (visitor-compatibility) consumption accumulators: one
/// per bit of the origin encoding (see `power/potential.rs`).
const EXTERNAL_ACCUMULATOR_SLOTS: usize = 31;

/// Maps an origin to its accumulator slot — the bit index of the
/// [`OriginBitSet`] encoding.
fn origin_slot(origin: PotentialOrigin) -> usize {
    OriginBitSet::single(origin).bits().trailing_zeros() as usize
}

/// Rebuilds a legacy [`LegacyPotential`] carrying `class`'s origin set and
/// raw: `Potential::new` for the first origin, then merges of the remaining
/// singletons — all at the identical raw, so every merge takes the ±1 mV
/// union branch and the result is order-insensitive.
fn materialize_potential(class: Potential) -> LegacyPotential {
    let mut origins = class.origins();
    let Some(first) = origins.next() else {
        return LegacyPotential::none();
    };
    let raw = class.raw();
    let mut built = LegacyPotential::new(first, raw);
    for origin in origins {
        built = built.merge(LegacyPotential::new(origin, raw));
    }
    built
}

/// The new engine's high-level entry point: owns the compiled plan, the
/// [`GraphState`] scratch, the runtime tables (borrowing relay coils from the
/// [`CircuitSpec`], which must outlive the grid), the controller instances,
/// the legacy-id↔node binding table, and the fixed materialization vector
/// backing the frozen `Ref<'_, crate::electrical::Potential>` signatures.
pub struct PowerGrid<'a> {
    plan: CompiledPlan,
    state: GraphState,
    tables: RuntimeTables<'a>,
    controllers: Vec<Box<dyn Controller>>,
    /// Every `NodeKind::Bus` node's bus type → node (derived from the spec;
    /// complete, so no caller-provided bus binding is needed).
    bus_nodes: HashMap<ElectricalBusType, NodeId>,
    /// Framework-id binding: which legacy [`ElectricalElementIdentifier`]
    /// corresponds to which node (buses, source output points, converter port
    /// nodes, …), fed at construction.
    element_nodes: HashMap<ElectricalElementIdentifier, NodeId>,
    /// Legacy-shaped potentials, one `RefCell` per node, refreshed from the
    /// class state after every evaluate. Fixed size — never reallocated.
    materialized: Vec<RefCell<LegacyPotential>>,
    /// Returned by reference for unknown bus types / unbound elements, exactly
    /// like the legacy engine's `none_potential`.
    none_potential: RefCell<LegacyPotential>,
    /// Per-origin accumulator for the [`ConsumePower`] visitor-compatibility
    /// write path; cleared at the start of every evaluate.
    external_consumption: [Power; EXTERNAL_ACCUMULATOR_SLOTS],
}

impl<'a> PowerGrid<'a> {
    /// Compiles `spec` (validating first) and builds the runtime tables.
    ///
    /// * `converter_origins`: each converter's [`PotentialOrigin`], indexed by
    ///   [`super::ids::ConverterSlot`] (see [`RuntimeTables::from_spec`]).
    /// * `controllers`: the [`Controller`] instances, indexed by controller
    ///   slot (the spec hands its stored instances over via
    ///   [`CircuitSpec::take_controllers`], or equivalent).
    /// * `identifier_bindings`: the legacy-id↔node mapping used by the
    ///   `ElectricalElement`-keyed trait methods. Bus identifiers should be
    ///   bound to their bus nodes so `consume_from_bus` and
    ///   `PowerConsumptionReport::is_powered` work like the legacy engine.
    ///
    /// Panics with the compile errors on an invalid spec (see the module docs).
    pub fn new(
        spec: &'a CircuitSpec,
        converter_origins: &[PotentialOrigin],
        controllers: Vec<Box<dyn Controller>>,
        identifier_bindings: &[(ElectricalElementIdentifier, NodeId)],
    ) -> Self {
        let plan =
            compile(spec).unwrap_or_else(|errors| panic!("power grid compile failed: {errors:?}"));
        let tables = RuntimeTables::from_spec(spec, converter_origins);
        let state = GraphState::new(&plan, &tables);
        let node_count = plan.node_count;
        let bus_nodes = spec
            .nodes()
            .iter()
            .filter_map(|node| match node.kind {
                NodeKind::Bus { bus_type } => Some((bus_type, node.id)),
                _ => None,
            })
            .collect();

        Self {
            plan,
            state,
            tables,
            controllers,
            bus_nodes,
            element_nodes: identifier_bindings.iter().copied().collect(),
            materialized: (0..node_count)
                .map(|_| RefCell::new(LegacyPotential::none()))
                .collect(),
            none_potential: RefCell::new(LegacyPotential::none()),
            external_consumption: [Power::new::<watt>(0.); EXTERNAL_ACCUMULATOR_SLOTS],
        }
    }

    /// Runs one tick: the compiled forward program, consumption and converter
    /// mirrors (see [`crate::power::runtime::evaluate`]), then refreshes the
    /// materialized legacy potentials. The external (visitor) consumption
    /// accumulator is cleared first — legacy `pre_tick` equivalent.
    pub fn evaluate(&mut self, mut tick: PowerTick<'_>, context: &UpdateContext) {
        self.external_consumption.fill(Power::new::<watt>(0.));
        evaluate(
            &self.plan,
            &mut self.state,
            &self.tables,
            &mut self.controllers,
            &mut tick,
            context,
        );
        self.materialize();
    }

    /// Writes a legacy-shaped potential for every node from its class state.
    /// Reuses the fixed vector; no allocation of the vector itself (the
    /// legacy `Potential`'s own small origin/element sets are rebuilt in
    /// place — inherent to the legacy value type).
    fn materialize(&mut self) {
        for (index, cell) in self.materialized.iter().enumerate() {
            let class = self.state.potential_of(NodeId(index as u32));
            let legacy = materialize_potential(class);
            *cell.borrow_mut() = legacy;
        }
    }

    /// The new Copy [`Potential`] of `node` (class potential after the last
    /// evaluate). `node` must be a plan node.
    #[inline]
    pub fn potential_of(&self, node: NodeId) -> Potential {
        self.state.potential_of(node)
    }

    /// The materialized legacy-shape potential of `node` — the reference the
    /// frozen `Ref` signatures hand out. `node` must be a plan node.
    pub fn materialized(&self, node: NodeId) -> Ref<'_, LegacyPotential> {
        self.materialized[node.0 as usize].borrow()
    }

    /// The exported `ELEC_{bus}_BUS_IS_POWERED` semantics (semantic invariant
    /// 5): class **raw > 0 V**, distinct from the origin-set based
    /// [`ElectricalBuses::is_powered`].
    #[inline]
    pub fn bus_is_powered_exported(&self, node: NodeId) -> bool {
        self.state.potential_of(node).raw().get::<volt>() > 0.0
    }

    /// The node bound to `bus_type` in the spec, if any.
    #[inline]
    pub fn bus_node(&self, bus_type: ElectricalBusType) -> Option<NodeId> {
        self.bus_nodes.get(&bus_type).copied()
    }

    /// Writes an external gate bit (a contactor closed bit whose producer is
    /// external) ahead of the next [`PowerGrid::evaluate`]. Gate bits persist
    /// across ticks like contactor positions.
    #[inline]
    pub fn set_gate(&mut self, gate: GateSlot, closed: bool) {
        self.state.set_gate(gate, closed);
    }

    /// Read-only access to the compiled plan (export table, consumption
    /// schedule, counts).
    #[inline]
    pub fn plan(&self) -> &CompiledPlan {
        &self.plan
    }

    /// Legacy `Electricity::bus_is_powered` semantics: the bus class's origin
    /// set is non-empty; unknown bus type → not powered.
    fn bus_is_powered(&self, bus_type: ElectricalBusType) -> bool {
        self.bus_nodes
            .get(&bus_type)
            .is_some_and(|&node| self.state.potential_of(node).is_powered())
    }

    /// The materialized potential of the node bound to `identifier`, or a
    /// reference to the shared none potential (legacy `output_of`/`input_of`
    /// fallback).
    fn bound_or_none(&self, identifier: ElectricalElementIdentifier) -> Ref<'_, LegacyPotential> {
        match self.element_nodes.get(&identifier) {
            Some(&node) => self.materialized(node),
            None => self.none_potential.borrow(),
        }
    }

    /// Records `power` against the current class of `node` exactly like the
    /// legacy `PotentialCollection::consume_from`: equal split over the class
    /// origin set; ignored when the class has no origins.
    fn record_external_consumption(&mut self, node: NodeId, power: Power) {
        let origins = self.state.potential_of(node).origin_set();
        if origins.is_empty() {
            return;
        }
        let share = power / origins.len() as f64;
        for origin in origins.iter() {
            self.external_consumption[origin_slot(origin)] += share;
        }
    }
}

impl ElectricalBuses for PowerGrid<'_> {
    fn potential_of(&'_ self, bus_type: ElectricalBusType) -> Ref<'_, LegacyPotential> {
        match self.bus_nodes.get(&bus_type) {
            Some(&node) => self.materialized(node),
            None => self.none_potential.borrow(),
        }
    }

    fn is_powered(&self, bus_type: ElectricalBusType) -> bool {
        self.bus_is_powered(bus_type)
    }

    fn any_is_powered(&self, bus_types: &[ElectricalBusType]) -> bool {
        bus_types
            .iter()
            .any(|&bus_type| self.bus_is_powered(bus_type))
    }
}

impl PowerConsumptionReport for PowerGrid<'_> {
    fn is_powered(&self, element: &impl ElectricalElement) -> bool {
        match self.element_nodes.get(&element.output_identifier()) {
            Some(&node) => self.state.potential_of(node).is_powered(),
            None => false,
        }
    }

    fn total_consumption_of(&self, origin: PotentialOrigin) -> Power {
        self.state.total_consumption_of(origin) + self.external_consumption[origin_slot(origin)]
    }
}

impl ConsumePower for PowerGrid<'_> {
    fn input_of(&'_ self, element: &impl ElectricalElement) -> Ref<'_, LegacyPotential> {
        self.bound_or_none(element.input_identifier())
    }

    fn consume_from_input(&mut self, element: &impl ElectricalElement, power: Power) {
        if let Some(&node) = self.element_nodes.get(&element.input_identifier()) {
            self.record_external_consumption(node, power);
        }
    }

    fn consume_from_bus(&mut self, bus_type: ElectricalBusType, power: Power) {
        if let Some(node) = self.bus_nodes.get(&bus_type).copied() {
            self.record_external_consumption(node, power);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use uom::si::{
        acceleration::meter_per_second_squared, angle::radian, length::meter, pressure::pascal,
        thermodynamic_temperature::kelvin, velocity::knot,
    };

    use crate::electrical::{ElectricalElementIdentifierProvider, ElectricalIdentifierProvider};
    use crate::shared::MachNumber;
    use crate::simulation::test::TestVariableRegistry;
    use crate::simulation::InitContext;

    use super::*;
    use crate::power::ids::{ConsumerSlot, ConverterSlot, SourceSlot};
    use crate::power::runtime::{
        BreakerCommands, ConsumerSupply, ConverterTable, DemandTable, NodeCutBits, SourceTable,
    };

    const DC_1: ElectricalBusType = ElectricalBusType::DirectCurrent(1);
    const DC_2: ElectricalBusType = ElectricalBusType::DirectCurrent(2);
    const BAT_1: PotentialOrigin = PotentialOrigin::Battery(1);

    fn volts(value: f64) -> ElectricPotential {
        ElectricPotential::new::<volt>(value)
    }

    fn watts(value: f64) -> Power {
        Power::new::<watt>(value)
    }

    fn watts_bits(power: Power) -> u64 {
        power.get::<watt>().to_bits()
    }

    // Narrow allow: UpdateContext::new is deprecated in favour of building
    // contexts through a SimulationTestBed, but a full bed per facade unit
    // test is unnecessary weight — the facade only reads `delta()`.
    #[allow(deprecated)]
    fn update_context() -> UpdateContext {
        let mut provider = ElectricalIdentifierProvider::new();
        let mut registry: TestVariableRegistry = Default::default();
        let mut init_context = InitContext::new(Default::default(), &mut provider, &mut registry);

        UpdateContext::new(
            &mut init_context,
            Duration::from_millis(100),
            0.,
            Velocity::new::<knot>(0.),
            Velocity::new::<knot>(0.),
            Velocity::new::<knot>(0.),
            Length::new::<meter>(0.),
            Pressure::new::<pascal>(101_325.),
            ThermodynamicTemperature::new::<kelvin>(288.15),
            true,
            Acceleration::new::<meter_per_second_squared>(0.),
            Acceleration::new::<meter_per_second_squared>(0.),
            Acceleration::new::<meter_per_second_squared>(0.),
            Angle::new::<radian>(0.),
            Angle::new::<radian>(0.),
            MachNumber(0.),
            Angle::new::<radian>(0.),
        )
    }

    struct FixedSources {
        outputs: Vec<Potential>,
    }

    impl SourceTable for FixedSources {
        fn poll(&mut self, slot: SourceSlot) -> Potential {
            self.outputs[slot.0 as usize]
        }
    }

    struct FixedDemand {
        demands: Vec<Power>,
    }

    impl DemandTable for FixedDemand {
        fn demand(
            &mut self,
            slot: ConsumerSlot,
            _supply: ConsumerSupply,
            _context: &UpdateContext,
        ) -> Power {
            self.demands[slot.0 as usize]
        }
    }

    struct NoConverters;

    impl ConverterTable for NoConverters {
        fn transform(&mut self, _slot: ConverterSlot, _input: Potential) -> Potential {
            Potential::none()
        }

        fn has_failed(&self, _slot: ConverterSlot) -> bool {
            false
        }

        fn mirror_draw(&mut self, _slot: ConverterSlot, _served: Power) -> Power {
            Power::new::<watt>(0.)
        }
    }

    struct NoInputs;
    static NO_INPUTS: NoInputs = NoInputs;

    struct BoundElement {
        id: ElectricalElementIdentifier,
    }

    impl ElectricalElement for BoundElement {
        fn input_identifier(&self) -> ElectricalElementIdentifier {
            self.id
        }

        fn output_identifier(&self) -> ElectricalElementIdentifier {
            self.id
        }

        fn is_conductive(&self) -> bool {
            true
        }
    }

    /// One battery behind a wire to DC 1, one consumer on the bus; DC 2 is
    /// declared but not connected to anything.
    struct FacadeFixture {
        spec: CircuitSpec,
        bus_node: NodeId,
        source_node: NodeId,
        bindings: Vec<(ElectricalElementIdentifier, NodeId)>,
    }

    impl FacadeFixture {
        fn new() -> Self {
            let mut spec = CircuitSpec::new();
            let bus = spec.bus(DC_1);
            let dead_bus = spec.bus(DC_2);
            assert_eq!(dead_bus.id().0, 1);
            let source = spec.source("Bat1", BAT_1);
            spec.wire(source.into(), bus.into());
            spec.consumer("PUMP").on(bus).build();
            Self {
                spec,
                bus_node: bus.id(),
                source_node: source.id(),
                bindings: Vec::new(),
            }
        }
    }

    fn run(grid: &mut PowerGrid, source_output: Potential, demand: Power) {
        let mut sources = FixedSources {
            outputs: vec![source_output],
        };
        let mut demand_table = FixedDemand {
            demands: vec![demand],
        };
        let mut converters = NoConverters;
        let tick = PowerTick {
            sources: &mut sources,
            converters: &mut converters,
            consumers: &mut demand_table,
            inputs: &NO_INPUTS,
            commands: BreakerCommands::none(),
            node_cuts: NodeCutBits::none(),
        };
        grid.evaluate(tick, &update_context());
    }

    #[test]
    fn compiles_and_runs_a_small_spec_powering_the_bus() {
        let fixture = FacadeFixture::new();
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(100.));

        let class = grid.potential_of(fixture.bus_node);
        assert!(class.is_powered());
        assert_eq!(class.raw().get::<volt>(), 28.);

        let materialized = grid.materialized(fixture.bus_node);
        assert!(materialized.is_powered());
        assert_eq!(materialized.raw_volts(), 28.);
        assert_eq!(materialized.origins_vec(), vec![BAT_1]);
    }

    #[test]
    fn trait_potential_of_returns_powered_and_unpowered_materializations() {
        let fixture = FacadeFixture::new();
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(0.));

        let powered = ElectricalBuses::potential_of(&grid, DC_1);
        assert!(powered.is_powered());
        assert_eq!(powered.raw_volts().to_bits(), 28f64.to_bits());

        // Declared but unpowered bus → none materialization (legacy:
        // registered identifier with no class).
        let unpowered = ElectricalBuses::potential_of(&grid, DC_2);
        assert!(!unpowered.is_powered());
        assert_eq!(unpowered.raw_volts(), 0.);
        assert!(unpowered.origins_vec().is_empty());

        assert!(ElectricalBuses::is_powered(&grid, DC_1));
        assert!(!ElectricalBuses::is_powered(&grid, DC_2));
        assert!(grid.any_is_powered(&[DC_2, DC_1]));
        assert!(!grid.any_is_powered(&[DC_2]));
    }

    #[test]
    fn unbound_bus_type_reads_the_none_potential_like_legacy() {
        let fixture = FacadeFixture::new();
        let grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        let unregistered =
            ElectricalBuses::potential_of(&grid, ElectricalBusType::DirectCurrentEssential);
        assert!(!unregistered.is_powered());
        assert_eq!(unregistered.raw_volts(), 0.);
        assert!(!ElectricalBuses::is_powered(
            &grid,
            ElectricalBusType::DirectCurrentEssential
        ));
    }

    #[test]
    fn total_consumption_of_after_evaluate() {
        let fixture = FacadeFixture::new();
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(90.));

        assert_eq!(
            watts_bits(grid.total_consumption_of(BAT_1)),
            watts_bits(watts(90.))
        );
        assert_eq!(
            watts_bits(grid.total_consumption_of(PotentialOrigin::External)),
            0f64.to_bits()
        );
    }

    #[test]
    fn consume_from_bus_compat_path_splits_over_class_origins() {
        let fixture = FacadeFixture::new();
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        // Scheduled demand 0 so the accumulator starts the tick clean.
        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(0.));

        grid.consume_from_bus(DC_1, watts(100.));
        assert_eq!(
            watts_bits(grid.total_consumption_of(BAT_1)),
            watts_bits(watts(100.))
        );

        // Unbound bus type: silently ignored, exactly like legacy.
        grid.consume_from_bus(ElectricalBusType::DirectCurrentEssential, watts(500.));
        assert_eq!(
            watts_bits(grid.total_consumption_of(BAT_1)),
            watts_bits(watts(100.))
        );

        // Unpowered (origin-less) class: ignored as well.
        grid.consume_from_bus(DC_2, watts(500.));
        assert_eq!(
            watts_bits(grid.total_consumption_of(BAT_1)),
            watts_bits(watts(100.))
        );
    }

    #[test]
    fn external_consumption_is_cleared_at_the_next_evaluate() {
        let fixture = FacadeFixture::new();
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(0.));
        grid.consume_from_bus(DC_1, watts(100.));
        assert_eq!(grid.total_consumption_of(BAT_1), watts(100.));

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(0.));
        assert_eq!(watts_bits(grid.total_consumption_of(BAT_1)), 0f64.to_bits());
    }

    #[test]
    fn bus_is_powered_exported_uses_raw_and_is_powered_uses_origins() {
        let fixture = FacadeFixture::new();
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        // Raw 0 V with an origin: predicate powered, exported discrete off
        // (semantic invariant 5 — raw lags origins for STATINV/EMG-fed
        // classes).
        run(&mut grid, Potential::new(BAT_1, volts(0.)), watts(0.));
        assert!(ElectricalBuses::is_powered(&grid, DC_1));
        assert!(!grid.bus_is_powered_exported(fixture.bus_node));

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(0.));
        assert!(grid.bus_is_powered_exported(fixture.bus_node));
    }

    #[test]
    fn bound_elements_use_the_identifier_binding_table() {
        let mut provider = ElectricalIdentifierProvider::new();
        let bat_id = provider.next_electrical_identifier();
        let bus_id = provider.next_electrical_identifier_for_bus(DC_1);

        let mut fixture = FacadeFixture::new();
        // Bind the source's framework id to its node, the bus id to its node.
        fixture.bindings = vec![(bat_id, fixture.source_node), (bus_id, fixture.bus_node)];
        let mut grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        run(&mut grid, Potential::new(BAT_1, volts(28.)), watts(0.));

        let source = BoundElement { id: bat_id };
        assert!(PowerConsumptionReport::is_powered(&grid, &source));
        {
            let input = grid.input_of(&source);
            assert!(input.is_powered());
        }

        // consume_from_input through the bound element feeds the bus class.
        grid.consume_from_input(&source, watts(40.));
        assert_eq!(grid.total_consumption_of(BAT_1), watts(40.));
    }

    #[test]
    fn unbound_elements_are_not_powered_and_reads_none() {
        let mut provider = ElectricalIdentifierProvider::new();
        let unbound_id = provider.next_electrical_identifier();

        let fixture = FacadeFixture::new();
        let grid = PowerGrid::new(&fixture.spec, &[], vec![], &fixture.bindings);

        let unbound = BoundElement { id: unbound_id };
        assert!(!PowerConsumptionReport::is_powered(&grid, &unbound));
        let input = grid.input_of(&unbound);
        assert!(!input.is_powered());
        assert_eq!(input.raw_volts(), 0.);
    }
}
