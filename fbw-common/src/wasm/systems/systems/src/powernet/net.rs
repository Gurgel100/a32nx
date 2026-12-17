//! The runtime half of `powernet`: [`PowerNet`] turns a [`PowerNetSpec`] into
//! live electricity-graph wiring, and [`PowerNetBinding`] binds the declared
//! generator and transformer ports to their physical device implementations.
//!
//! # Wiring a network each tick
//!
//! The network's owner, from its `update_before_power_distribution`, pushes in
//! any external booleans, builds a binding and wires:
//!
//! ```ignore
//! let binding = PowerNetBinding::new()
//!     .with_source("ENG_GEN_1", &self.engine_gen_1)
//!     .with_transformer("TR_1", &self.tr_1);
//! self.power_net.set_input("TR_1_FAILED", self.tr_1.has_failed());
//! self.power_net.wire(context, electricity, &binding);
//! ```
//!
//! # Ordering semantics
//!
//! Elements are evaluated in declaration order against the *live, partially
//! built* electricity graph, mirroring the hand-written wiring this language
//! replaces: a contactor declared later sees the edges emitted earlier in the
//! same tick. The only structural requirement is that wires flowing into a
//! transformer's input are declared before the transformer (enforced by a
//! debug assertion); wires leaving the transformer are always emitted after
//! its `transform_in`.

use rustc_hash::{FxHashMap, FxHashSet};
use uom::si::{electric_potential::volt, f64::*, power::watt};

use crate::{
    electrical::{
        ElectricalElement, ElectricalElementIdentifier, ElectricalElementIdentifierProvider,
        Electricity, ElectricitySource, ElectricityTransformer, Potential,
    },
    failures::{Failure, FailureType},
    shared::{ConsumePower, ElectricalBusType, ElectricalBuses},
    simulation::{
        InitContext, SimulationElement, SimulationElementVisitor, SimulatorWriter, UpdateContext,
        VariableIdentifier, Write,
    },
};

use super::{
    expr::Expr,
    relay::{RelayLogic, RelayState},
    spec::{ConsumerSpec, ElementKind, PowerNetSpec},
};

// Implements the electrical traits for trait objects so that devices bound via
// [`PowerNetBinding`] can be handed to [`Electricity::supplied_by`] and
// [`Electricity::transform_in`].

impl ElectricalElement for &dyn ElectricitySource {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        (**self).input_identifier()
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        (**self).output_identifier()
    }

    fn is_conductive(&self) -> bool {
        (**self).is_conductive()
    }
}

impl ElectricitySource for &dyn ElectricitySource {
    fn output_potential(&self) -> Potential {
        (**self).output_potential()
    }
}

impl ElectricalElement for &dyn ElectricityTransformer {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        (**self).input_identifier()
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        (**self).output_identifier()
    }

    fn is_conductive(&self) -> bool {
        (**self).is_conductive()
    }
}

impl ElectricityTransformer for &dyn ElectricityTransformer {
    fn transform(&self, input: std::cell::Ref<Potential>) -> Potential {
        (**self).transform(input)
    }
}

/// Associates the generator and transformer names declared in a network
/// description with the physical devices implementing them, for one wiring
/// pass.
#[derive(Default)]
pub struct PowerNetBinding<'a> {
    sources: FxHashMap<&'static str, &'a dyn ElectricitySource>,
    transformers: FxHashMap<&'static str, &'a dyn ElectricityTransformer>,
}

impl<'a> PowerNetBinding<'a> {
    pub fn new() -> PowerNetBinding<'a> {
        PowerNetBinding {
            sources: FxHashMap::default(),
            transformers: FxHashMap::default(),
        }
    }

    /// Binds the generator port `name` to the given physical source.
    pub fn with_source(mut self, name: &'static str, source: &'a dyn ElectricitySource) -> Self {
        self.sources.insert(name, source);
        self
    }

    /// Binds the transformer port `name` to the given physical converter.
    pub fn with_transformer(
        mut self,
        name: &'static str,
        transformer: &'a dyn ElectricityTransformer,
    ) -> Self {
        self.transformers.insert(name, transformer);
        self
    }
}

/// The identifier shape of a wired node: single-identifier elements (buses,
/// sources, contactors, breakers) and two-identifier transformers.
#[derive(Debug, Clone, Copy)]
enum NodeIds {
    Single(ElectricalElementIdentifier),
    Transformer {
        input: ElectricalElementIdentifier,
        output: ElectricalElementIdentifier,
    },
}

/// A lightweight element handle which lets a network node take part in
/// [`Electricity::flow`] with this tick's conductivity.
#[derive(Debug, Clone, Copy)]
struct Handle {
    ids: NodeIds,
    conductive: bool,
}

impl Handle {
    fn new(ids: NodeIds, conductive: bool) -> Handle {
        Handle { ids, conductive }
    }
}

impl ElectricalElement for Handle {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        match self.ids {
            NodeIds::Single(identifier) => identifier,
            NodeIds::Transformer { input, .. } => input,
        }
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        match self.ids {
            NodeIds::Single(identifier) => identifier,
            NodeIds::Transformer { output, .. } => output,
        }
    }

    fn is_conductive(&self) -> bool {
        self.conductive
    }
}

/// A running power distribution network built from a [`PowerNetSpec`].
pub struct PowerNet {
    spec: PowerNetSpec,

    /// Element index (position in `spec.elements`) by name.
    element_index: FxHashMap<&'static str, usize>,
    /// Wire indices incident to each element.
    adjacency: Vec<Vec<usize>>,

    /// Node ids assigned at construction (buses and switching devices).
    assigned_ids: Vec<Option<NodeIds>>,

    bus_powered_ids: Vec<Option<VariableIdentifier>>,
    bus_potential_normal_ids: Vec<Option<VariableIdentifier>>,
    contactor_closed_ids: Vec<Option<VariableIdentifier>>,
    breaker_tripped_ids: Vec<Option<VariableIdentifier>>,

    bus_failures: Vec<Option<Failure>>,
    relay_states: Vec<Option<RelayState>>,

    inputs: FxHashMap<&'static str, bool>,
    manual_trips: FxHashMap<&'static str, bool>,
    demand_overrides: FxHashMap<&'static str, f64>,

    // ---- per wiring pass state ----
    resolved: Vec<bool>,
    conductive: Vec<bool>,
    node_ids: Vec<Option<NodeIds>>,
    emitted_wires: Vec<bool>,
    /// Element index at which a wire was emitted (for ordering assertions).
    emitted_at: Vec<Option<usize>>,
    transformer_done: Vec<bool>,
    transformer_done_at: Vec<Option<usize>>,
    /// Whether each switching element currently conducts.
    closed: Vec<bool>,
    /// Whether each circuit breaker is currently tripped.
    tripped: Vec<bool>,

    // ---- distribution caches, refreshed in receive_power ----
    bus_potential: Vec<Option<ElectricPotential>>,
    bus_powered_cache: Vec<Option<bool>>,
}

impl PowerNet {
    /// Builds the network, assigning electrical identifiers and simulator
    /// variables to every declared element.
    pub fn new(spec: PowerNetSpec, context: &mut InitContext) -> PowerNet {
        spec.validate();

        let count = spec.elements.len();
        let mut element_index = FxHashMap::default();
        let mut adjacency = vec![Vec::new(); count];
        for (index, element) in spec.elements.iter().enumerate() {
            element_index.insert(element.name, index);
        }
        for (wire_index, wire) in spec.wires.iter().enumerate() {
            let from = element_index[wire.from];
            let to = element_index[wire.to];
            adjacency[from].push(wire_index);
            adjacency[to].push(wire_index);
        }

        let mut assigned_ids = Vec::with_capacity(count);
        let mut bus_powered_ids = Vec::with_capacity(count);
        let mut bus_potential_normal_ids = Vec::with_capacity(count);
        let mut contactor_closed_ids = Vec::with_capacity(count);
        let mut breaker_tripped_ids = Vec::with_capacity(count);
        let mut bus_failures = Vec::with_capacity(count);
        let mut relay_states = Vec::with_capacity(count);
        let mut closed = Vec::with_capacity(count);
        let mut tripped = Vec::with_capacity(count);

        for element in &spec.elements {
            let (assigned_id, bus_powered_id, bus_potential_normal_id, bus_failure) = if element
                .kind
                == ElementKind::Bus
            {
                let bus_type = element
                    .bus_type
                    .expect("powernet: bus elements must declare a bus type");
                (
                    Some(NodeIds::Single(
                        context.next_electrical_identifier_for_bus(bus_type),
                    )),
                    Some(context.get_identifier(format!("ELEC_{bus_type}_BUS_IS_POWERED"))),
                    Some(context.get_identifier(format!("ELEC_{bus_type}_BUS_POTENTIAL_NORMAL"))),
                    Some(Failure::new(FailureType::ElectricalBus(bus_type))),
                )
            } else {
                (None, None, None, None)
            };

            let contactor_closed_id = (element.kind == ElementKind::Contactor).then(|| {
                context.get_identifier(format!("ELEC_CONTACTOR_{}_IS_CLOSED", element.name))
            });
            let breaker_tripped_id = (element.kind == ElementKind::CircuitBreaker).then(|| {
                context.get_identifier(format!("ELEC_BREAKER_{}_IS_TRIPPED", element.name))
            });

            // Generator and transformer node ids come from the bound devices
            // at wire time; contactors and breakers get their own identifier.
            let assigned_id = assigned_id.or_else(|| {
                matches!(
                    element.kind,
                    ElementKind::Contactor | ElementKind::CircuitBreaker
                )
                .then(|| NodeIds::Single(context.next_electrical_identifier()))
            });

            let relay_state = element
                .logic
                .as_ref()
                .map(|logic| RelayState::new(logic, element.starting_closed));

            let is_switching_device = matches!(
                element.kind,
                ElementKind::Contactor | ElementKind::CircuitBreaker
            );
            let initial_closed = is_switching_device && element.starting_closed;

            assigned_ids.push(assigned_id);
            bus_powered_ids.push(bus_powered_id);
            bus_potential_normal_ids.push(bus_potential_normal_id);
            contactor_closed_ids.push(contactor_closed_id);
            breaker_tripped_ids.push(breaker_tripped_id);
            bus_failures.push(bus_failure);
            relay_states.push(relay_state);
            closed.push(initial_closed);
            tripped.push(is_switching_device && !initial_closed);
        }

        let wire_count = spec.wires.len();

        PowerNet {
            spec,
            element_index,
            adjacency,
            assigned_ids,
            bus_powered_ids,
            bus_potential_normal_ids,
            contactor_closed_ids,
            breaker_tripped_ids,
            bus_failures,
            relay_states,
            inputs: FxHashMap::default(),
            manual_trips: FxHashMap::default(),
            demand_overrides: FxHashMap::default(),
            resolved: vec![false; count],
            conductive: vec![false; count],
            node_ids: vec![None; count],
            emitted_wires: vec![false; wire_count],
            emitted_at: vec![None; wire_count],
            transformer_done: vec![false; count],
            transformer_done_at: vec![None; count],
            closed,
            tripped,
            bus_potential: vec![None; count],
            bus_powered_cache: vec![None; count],
        }
    }

    /// The network description this runtime was built from.
    pub fn spec(&self) -> &PowerNetSpec {
        &self.spec
    }

    /// Pushes an external boolean input, readable from guards as
    /// [`Signal::Input`](super::expr::Signal::Input). Inputs persist across
    /// ticks until set again.
    pub fn set_input(&mut self, name: &'static str, value: bool) {
        self.inputs.insert(name, value);
    }

    /// Manually trips (or, with `tripped = false`, releases) a circuit
    /// breaker. Manual trips are OR-ed with the breaker's trip guard.
    pub fn trip(&mut self, breaker: &'static str, tripped: bool) {
        self.manual_trips.insert(breaker, tripped);
    }

    /// Overrides a consumer's demand (in watts) for subsequent ticks.
    pub fn set_consumer_demand(&mut self, consumer: &'static str, demand_watts: f64) {
        self.demand_overrides.insert(consumer, demand_watts);
    }

    /// Whether the bus with the given name was powered as of the latest power
    /// distribution.
    pub fn is_bus_powered(&self, bus: &str) -> bool {
        self.bus_index(bus)
            .and_then(|index| self.bus_powered_cache[index])
            .unwrap_or(false)
    }

    /// Whether the contactor with the given name closed during the latest
    /// wiring pass.
    pub fn is_contactor_closed(&self, contactor: &str) -> bool {
        self.element_index
            .get(contactor)
            .filter(|index| self.spec.elements[**index].kind == ElementKind::Contactor)
            .map(|index| self.closed[*index])
            .unwrap_or(false)
    }

    /// Whether the circuit breaker with the given name is tripped as of the
    /// latest wiring pass.
    pub fn is_breaker_tripped(&self, breaker: &str) -> bool {
        self.element_index
            .get(breaker)
            .filter(|index| self.spec.elements[**index].kind == ElementKind::CircuitBreaker)
            .map(|index| self.tripped[*index])
            .unwrap_or(false)
    }

    /// Wires the network into the electricity graph for this tick: supplies
    /// every bound generator, evaluates all switching devices in declaration
    /// order against the live graph, and emits the edges.
    pub fn wire(
        &mut self,
        context: &UpdateContext,
        electricity: &mut Electricity,
        binding: &PowerNetBinding,
    ) {
        let count = self.spec.elements.len();
        for index in 0..count {
            self.resolved[index] = false;
            self.conductive[index] = false;
            self.node_ids[index] = None;
            self.transformer_done[index] = false;
            self.transformer_done_at[index] = None;
        }
        for wire in 0..self.spec.wires.len() {
            self.emitted_wires[wire] = false;
            self.emitted_at[wire] = None;
        }

        // Pass 1: supply generators and resolve node ids and static
        // conductivity. `supplied_by` is order independent with respect to
        // flows, so doing it up front is safe and lets every guard observe
        // source state.
        for index in 0..count {
            let kind = self.spec.elements[index].kind;
            let name = self.spec.elements[index].name;
            match kind {
                ElementKind::Bus => {
                    let failed = self.bus_failures[index]
                        .as_ref()
                        .map(Failure::is_active)
                        .unwrap_or(false);
                    let ids = self.assigned_ids[index];
                    self.resolve(index, ids, !failed);
                }
                ElementKind::Generator => {
                    if let Some(source) = binding.sources.get(name).copied() {
                        electricity.supplied_by(&source);
                        let ids = Some(NodeIds::Single(source.output_identifier()));
                        self.resolve(index, ids, true);
                    }
                }
                ElementKind::Transformer => {
                    if let Some(transformer) = binding.transformers.get(name).copied() {
                        let ids = Some(NodeIds::Transformer {
                            input: transformer.input_identifier(),
                            output: transformer.output_identifier(),
                        });
                        self.resolve(index, ids, true);
                    }
                }
                ElementKind::Contactor | ElementKind::CircuitBreaker => {}
            }
        }

        // Emit wires between elements which are already resolved (buses,
        // generators, and wires between them).
        for index in 0..count {
            if self.resolved[index] {
                self.emit_incident_wires(index, usize::MIN, electricity);
            }
        }

        // Main pass: evaluate switching devices and transformers in
        // declaration order.
        for index in 0..count {
            let kind = self.spec.elements[index].kind;
            match kind {
                ElementKind::Contactor => {
                    let guard = {
                        let expr = self.spec.elements[index]
                            .guard
                            .as_ref()
                            .expect("contactor has a guard");
                        self.evaluate(expr, electricity)
                    };
                    let logic = self.spec.elements[index]
                        .logic
                        .clone()
                        .expect("contactor has logic");
                    let reset = match &logic {
                        RelayLogic::LatchedTrue { reset } => self.evaluate(reset, electricity),
                        _ => false,
                    };

                    let closed = self.relay_states[index]
                        .as_mut()
                        .expect("contactor has a relay state")
                        .update(context, &logic, guard, reset);

                    let ids = self.assigned_ids[index];
                    self.closed[index] = closed;
                    self.tripped[index] = !closed;
                    self.resolve(index, ids, closed);
                    self.emit_incident_wires(index, index, electricity);
                }
                ElementKind::CircuitBreaker => {
                    let name = self.spec.elements[index].name;
                    let tripped_guard = {
                        let expr = self.spec.elements[index]
                            .guard
                            .as_ref()
                            .expect("circuit breaker has a guard");
                        self.evaluate(expr, electricity)
                    };
                    let manual = self.manual_trips.get(name).copied().unwrap_or(false);
                    let closed = !(tripped_guard || manual);

                    let ids = self.assigned_ids[index];
                    self.closed[index] = closed;
                    self.tripped[index] = !closed;
                    self.resolve(index, ids, closed);
                    self.emit_incident_wires(index, index, electricity);
                }
                ElementKind::Transformer => {
                    let name = self.spec.elements[index].name;
                    if self.resolved[index] && !self.transformer_done[index] {
                        if let Some(transformer) = binding.transformers.get(name).copied() {
                            electricity.transform_in(&transformer);
                        }
                        self.transformer_done[index] = true;
                        self.transformer_done_at[index] = Some(index);
                        self.emit_incident_wires(index, index, electricity);
                    }
                }
                ElementKind::Bus | ElementKind::Generator => {}
            }
        }

        self.check_transformer_wire_ordering();
    }

    fn resolve(&mut self, index: usize, ids: Option<NodeIds>, conductive: bool) {
        self.node_ids[index] = ids;
        self.conductive[index] = conductive;
        self.resolved[index] = true;
    }

    fn emit_incident_wires(
        &mut self,
        index: usize,
        position: usize,
        electricity: &mut Electricity,
    ) {
        let wire_indices = self.adjacency[index].clone();
        for wire_index in wire_indices {
            if self.emitted_wires[wire_index] {
                continue;
            }
            let wire = self.spec.wires[wire_index];
            let from = self.element_index[wire.from];
            let to = self.element_index[wire.to];

            if !self.resolved[from] || !self.resolved[to] {
                continue;
            }
            // Edges leaving a transformer must wait for its transform_in.
            if self.spec.elements[from].kind == ElementKind::Transformer
                && !self.transformer_done[from]
            {
                continue;
            }

            let from_ids = self.node_ids[from].expect("resolved elements have ids");
            let to_ids = self.node_ids[to].expect("resolved elements have ids");
            electricity.flow(
                &Handle::new(from_ids, self.conductive[from]),
                &Handle::new(to_ids, self.conductive[to]),
            );
            self.emitted_wires[wire_index] = true;
            self.emitted_at[wire_index] = Some(position);
        }
    }

    fn evaluate(&self, expr: &Expr, electricity: &Electricity) -> bool {
        match expr {
            Expr::Const(value) => *value,
            Expr::Signal(signal) => match signal {
                super::expr::Signal::ElementPowered(name) => self
                    .element_index
                    .get(*name)
                    .map(|index| {
                        self.node_ids[*index]
                            .map(|ids| {
                                electricity.is_powered(&Handle::new(ids, self.conductive[*index]))
                            })
                            .unwrap_or(false)
                    })
                    .unwrap_or(false),
                super::expr::Signal::ContactorClosed(name) => self
                    .element_index
                    .get(*name)
                    .map(|index| {
                        debug_assert!(
                            self.resolved[*index],
                            "powernet: guard read contactor '{name}' before it was evaluated this tick"
                        );
                        self.closed[*index]
                    })
                    .unwrap_or(false),
                super::expr::Signal::BreakerClosed(name) => self
                    .element_index
                    .get(*name)
                    .map(|index| {
                        debug_assert!(
                            self.resolved[*index],
                            "powernet: guard read breaker '{name}' before it was evaluated this tick"
                        );
                        self.closed[*index]
                    })
                    .unwrap_or(false),
                super::expr::Signal::Input(name) => self.inputs.get(*name).copied().unwrap_or(false),
            },
            Expr::All(operands) => operands
                .iter()
                .all(|operand| self.evaluate(operand, electricity)),
            Expr::Any(operands) => operands
                .iter()
                .any(|operand| self.evaluate(operand, electricity)),
            Expr::Not(operand) => !self.evaluate(operand, electricity),
        }
    }

    fn check_transformer_wire_ordering(&self) {
        for (index, element) in self.spec.elements.iter().enumerate() {
            if element.kind != ElementKind::Transformer {
                continue;
            }
            let Some(done_at) = self.transformer_done_at[index] else {
                continue;
            };
            let wire_indices = self.adjacency[index].clone();
            for wire_index in wire_indices {
                if !self.emitted_wires[wire_index] {
                    continue;
                }
                let wire = self.spec.wires[wire_index];
                let is_incoming = wire.to == element.name;
                let emitted_at = self.emitted_at[wire_index].unwrap_or(usize::MIN);
                if is_incoming {
                    debug_assert!(
                        emitted_at <= done_at,
                        "powernet: wire {} -> {} was emitted after the transformer was energised; declare wires into a transformer before the transformer",
                        wire.from,
                        wire.to
                    );
                } else {
                    debug_assert!(
                        emitted_at >= done_at,
                        "powernet: wire {} -> {} was emitted before the transformer was energised",
                        wire.from,
                        wire.to
                    );
                }
            }
        }
    }

    fn bus_index(&self, bus: &str) -> Option<usize> {
        self.element_index
            .get(bus)
            .copied()
            .filter(|index| self.spec.elements[*index].kind == ElementKind::Bus)
    }

    fn demand_of(&self, consumer: &ConsumerSpec) -> Power {
        let watts = self
            .demand_overrides
            .get(consumer.name)
            .copied()
            .unwrap_or(consumer.demand_watts);
        Power::new::<watt>(watts.max(0.))
    }
}

impl SimulationElement for PowerNet {
    fn accept<T: SimulationElementVisitor>(&mut self, visitor: &mut T) {
        for failure in self.bus_failures.iter_mut().flatten() {
            failure.accept(visitor);
        }

        visitor.visit(self);
    }

    fn write(&self, writer: &mut SimulatorWriter) {
        for (index, element) in self.spec.elements.iter().enumerate() {
            match element.kind {
                ElementKind::Bus => {
                    if let ElectricalBusType::Sub(_) = element.bus_type.unwrap() {
                        // Sub buses are not written towards the simulator.
                        continue;
                    }
                    if let Some(identifier) = &self.bus_powered_ids[index] {
                        let powered = self.bus_potential[index]
                            .map(|potential| potential > ElectricPotential::new::<volt>(0.))
                            .unwrap_or(false);
                        writer.write(identifier, powered);
                    }
                    if element.bus_type == Some(ElectricalBusType::DirectCurrentBattery) {
                        if let Some(identifier) = &self.bus_potential_normal_ids[index] {
                            let normal = self.bus_potential[index]
                                .map(|potential| potential > ElectricPotential::new::<volt>(25.))
                                .unwrap_or(false);
                            writer.write(identifier, normal);
                        }
                    }
                }
                ElementKind::Contactor => {
                    if let Some(identifier) = &self.contactor_closed_ids[index] {
                        writer.write(identifier, self.closed[index]);
                    }
                }
                ElementKind::CircuitBreaker => {
                    if let Some(identifier) = &self.breaker_tripped_ids[index] {
                        writer.write(identifier, self.tripped[index]);
                    }
                }
                _ => {}
            }
        }
    }

    fn receive_power(&mut self, buses: &impl ElectricalBuses) {
        for (index, element) in self.spec.elements.iter().enumerate() {
            if element.kind == ElementKind::Bus {
                let bus_type = element.bus_type.expect("buses have a bus type");
                self.bus_potential[index] = Some(buses.potential_of(bus_type).raw());
                self.bus_powered_cache[index] = Some(buses.is_powered(bus_type));
            }
        }
    }

    fn consume_power<T: ConsumePower>(&mut self, _context: &UpdateContext, power: &mut T) {
        for consumer in &self.spec.consumers {
            let bus_index = self.bus_index(consumer.bus).expect("validated bus");
            if self.bus_powered_cache[bus_index].unwrap_or(false) {
                let bus_type = self.spec.elements[bus_index]
                    .bus_type
                    .expect("buses have a bus type");
                let demand = self.demand_of(consumer);
                power.consume_from_bus(bus_type, demand);
            }
        }
    }

    fn receive_failure(&mut self, active_failures: &FxHashSet<FailureType>) {
        for failure in self.bus_failures.iter_mut().flatten() {
            failure.receive_failure(active_failures);
        }
    }
}
