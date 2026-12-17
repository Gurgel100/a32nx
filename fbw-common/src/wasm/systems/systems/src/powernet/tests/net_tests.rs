//! Semantics tests for [`PowerNet`]: the per-tick wiring pass, guard
//! evaluation against the live graph, circuit breakers, consumer demand
//! accounting (including re-origining through transformers), bus failures,
//! simulator-variable export, and unbound device ports.
//!
//! All tests drive a small [`Aircraft`] through a [`SimulationTestBed`], which
//! wires the network in `update_before_power_distribution` exactly like a real
//! aircraft owner would. Element declaration order follows the evaluation
//! order documented in DESIGN.md: wires into a transformer's input are
//! declared before the transformer element, and a guard only observes
//! switching devices declared earlier in the same spec.

use std::cell::Ref;
use std::ops::Not;

use uom::si::{electric_potential::volt, f64::*, power::watt};

use crate::{
    electrical::{
        test::TestElectricitySource, ElectricalElement, ElectricalElementIdentifier,
        ElectricalElementIdentifierProvider, Electricity, ElectricityTransformer, Potential,
    },
    failures::FailureType,
    powernet::{
        expr::{breaker_closed, bus, contactor_closed, input, source, Expr},
        relay::RelayLogic,
        PowerNet, PowerNetBinding, PowerNetSpec,
    },
    shared::{ConsumePower, ElectricalBusType, PotentialOrigin, PowerConsumptionReport},
    simulation::{
        test::{ReadByName, SimulationTestBed, TestBed},
        Aircraft, InitContext, SimulationElement, SimulationElementVisitor, UpdateContext,
    },
};

/// A minimal fake transformer modeled on the `TestTransformer` fake in
/// `electrical/mod.rs` tests: it outputs a fixed rectifier origin whenever its
/// input side is energised.
struct TestTransformer {
    input_identifier: ElectricalElementIdentifier,
    output_identifier: ElectricalElementIdentifier,
}
impl TestTransformer {
    fn new(context: &mut InitContext) -> Self {
        Self {
            input_identifier: context.next_electrical_identifier(),
            output_identifier: context.next_electrical_identifier(),
        }
    }
}
impl ElectricalElement for TestTransformer {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        self.input_identifier
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        self.output_identifier
    }

    fn is_conductive(&self) -> bool {
        true
    }
}
impl ElectricityTransformer for TestTransformer {
    fn transform(&self, input: Ref<Potential>) -> Potential {
        if input.is_powered() {
            Potential::new(
                PotentialOrigin::TransformerRectifier(1),
                ElectricPotential::new::<volt>(28.),
            )
        } else {
            Potential::none()
        }
    }
}

/// A test aircraft owning a [`PowerNet`] plus the physical devices bound to
/// its declared generator/transformer ports. The generator port names match
/// the specs below; `bind_gen1` exists to exercise unbound ports.
struct NetTestAircraft {
    net: PowerNet,
    gen1: TestElectricitySource,
    gen2: TestElectricitySource,
    tr: TestTransformer,
    bind_gen1: bool,
}

impl NetTestAircraft {
    fn new(spec: PowerNetSpec, context: &mut InitContext) -> Self {
        Self {
            net: PowerNet::new(spec, context),
            gen1: TestElectricitySource::powered(context, PotentialOrigin::EngineGenerator(1)),
            gen2: TestElectricitySource::powered(context, PotentialOrigin::EngineGenerator(2)),
            tr: TestTransformer::new(context),
            bind_gen1: true,
        }
    }
}

impl Aircraft for NetTestAircraft {
    fn update_before_power_distribution(
        &mut self,
        context: &UpdateContext,
        electricity: &mut Electricity,
    ) {
        let mut binding = PowerNetBinding::new().with_transformer("TR", &self.tr);
        if self.bind_gen1 {
            binding = binding.with_source("GEN1", &self.gen1);
        }
        binding = binding.with_source("GEN2", &self.gen2);
        self.net.wire(context, electricity, &binding);
    }
}

impl SimulationElement for NetTestAircraft {
    fn accept<T: SimulationElementVisitor>(&mut self, visitor: &mut T) {
        self.net.accept(visitor);
        visitor.visit(self);
    }

    fn consume_power_in_converters<T: ConsumePower>(
        &mut self,
        _context: &UpdateContext,
        consumption: &mut T,
    ) {
        // Book the DC-side load back onto the transformer's AC input, the way
        // the real TransformerRectifier does.
        let dc_power = consumption.total_consumption_of(PotentialOrigin::TransformerRectifier(1));
        consumption.consume_from_input(&self.tr, dc_power);
    }
}

fn bed_with(spec: PowerNetSpec) -> SimulationTestBed<NetTestAircraft> {
    SimulationTestBed::new(move |context| NetTestAircraft::new(spec, context))
}

fn set_input(bed: &mut SimulationTestBed<NetTestAircraft>, name: &'static str, value: bool) {
    bed.command(move |aircraft| aircraft.net.set_input(name, value));
}

fn trip(bed: &mut SimulationTestBed<NetTestAircraft>, breaker: &'static str, tripped: bool) {
    bed.command(move |aircraft| aircraft.net.trip(breaker, tripped));
}

fn set_demand(bed: &mut SimulationTestBed<NetTestAircraft>, consumer: &'static str, watts: f64) {
    bed.command(move |aircraft| aircraft.net.set_consumer_demand(consumer, watts));
}

fn set_bind_gen1(bed: &mut SimulationTestBed<NetTestAircraft>, bind: bool) {
    bed.command(move |aircraft| aircraft.bind_gen1 = bind);
}

fn bus_powered(bed: &SimulationTestBed<NetTestAircraft>, bus: &str) -> bool {
    bed.query(|aircraft| aircraft.net.is_bus_powered(bus))
}

fn contactor_is_closed(bed: &SimulationTestBed<NetTestAircraft>, contactor: &str) -> bool {
    bed.query(|aircraft| aircraft.net.is_contactor_closed(contactor))
}

fn breaker_is_tripped(bed: &SimulationTestBed<NetTestAircraft>, breaker: &str) -> bool {
    bed.query(|aircraft| aircraft.net.is_breaker_tripped(breaker))
}

fn consumption_of(bed: &SimulationTestBed<NetTestAircraft>, origin: PotentialOrigin) -> Power {
    bed.query_elec(|_, electricity| electricity.total_consumption_of(origin))
}

// ---------------------------------------------------------------------------
// 1. Generator -> contactor -> bus
// ---------------------------------------------------------------------------

#[test]
fn contactor_with_true_guard_energises_bus() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .generator("GEN1")
            .contactor("GEN_CONT", RelayLogic::Instant, Expr::always(true))
            .wire("GEN1", "GEN_CONT")
            .wire("GEN_CONT", "AC_1")
            .build(),
    );

    bed.run();

    assert!(contactor_is_closed(&bed, "GEN_CONT"));
    assert!(bus_powered(&bed, "AC_1"));
}

#[test]
fn contactor_opens_and_closes_with_its_guard_input() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .generator("GEN1")
            .contactor("GEN_CONT", RelayLogic::Instant, input("GEN_CONT_CLOSE"))
            .wire("GEN1", "GEN_CONT")
            .wire("GEN_CONT", "AC_1")
            .build(),
    );

    // Unset inputs read false, so the contactor starts out open.
    bed.run();
    assert!(!contactor_is_closed(&bed, "GEN_CONT"));
    assert!(!bus_powered(&bed, "AC_1"));

    set_input(&mut bed, "GEN_CONT_CLOSE", true);
    bed.run();
    assert!(contactor_is_closed(&bed, "GEN_CONT"));
    assert!(bus_powered(&bed, "AC_1"));

    set_input(&mut bed, "GEN_CONT_CLOSE", false);
    bed.run();
    assert!(
        !contactor_is_closed(&bed, "GEN_CONT"),
        "instant relay drops immediately"
    );
    assert!(!bus_powered(&bed, "AC_1"));
}

#[test]
fn contactor_declared_starting_closed_reports_closed_before_first_wiring() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .generator("GEN1")
            .contactor_starting_closed("GEN_CONT", RelayLogic::Instant, Expr::always(false))
            .wire("GEN1", "GEN_CONT")
            .wire("GEN_CONT", "AC_1")
            .build(),
    );

    assert!(
        contactor_is_closed(&bed, "GEN_CONT"),
        "starting_closed contactors read closed before the first wiring pass"
    );

    bed.run();

    assert!(
        !contactor_is_closed(&bed, "GEN_CONT"),
        "the first wiring pass evaluates the (false) guard"
    );
    assert!(!bus_powered(&bed, "AC_1"));
}

// ---------------------------------------------------------------------------
// 2. Circuit breakers
// ---------------------------------------------------------------------------

#[test]
fn manually_tripped_breaker_unpowers_bus_and_release_restores() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("DC_1", ElectricalBusType::DirectCurrent(1))
            .generator("GEN1")
            .circuit_breaker("CB_FUEL", Expr::always(false))
            .wire("GEN1", "CB_FUEL")
            .wire("CB_FUEL", "DC_1")
            .build(),
    );

    bed.run();
    assert!(
        !breaker_is_tripped(&bed, "CB_FUEL"),
        "breakers start closed"
    );
    assert!(bus_powered(&bed, "DC_1"));

    trip(&mut bed, "CB_FUEL", true);
    bed.run();
    assert!(breaker_is_tripped(&bed, "CB_FUEL"));
    assert!(!bus_powered(&bed, "DC_1"), "the trip interrupts the bus");

    trip(&mut bed, "CB_FUEL", false);
    bed.run();
    assert!(!breaker_is_tripped(&bed, "CB_FUEL"));
    assert!(
        bus_powered(&bed, "DC_1"),
        "releasing the manual trip restores power"
    );
}

#[test]
fn breaker_trip_guard_trips_and_manual_release_cannot_close_it() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("DC_1", ElectricalBusType::DirectCurrent(1))
            .generator("GEN1")
            .circuit_breaker("CB_FUEL", input("OVERLOAD"))
            .wire("GEN1", "CB_FUEL")
            .wire("CB_FUEL", "DC_1")
            .build(),
    );

    bed.run();
    assert!(!breaker_is_tripped(&bed, "CB_FUEL"));
    assert!(bus_powered(&bed, "DC_1"));

    set_input(&mut bed, "OVERLOAD", true);
    bed.run();
    assert!(
        breaker_is_tripped(&bed, "CB_FUEL"),
        "the trip guard trips the breaker"
    );
    assert!(!bus_powered(&bed, "DC_1"));

    // Manual state is OR-ed with the trip guard: releasing manually while the
    // guard still trips must keep the breaker open.
    trip(&mut bed, "CB_FUEL", false);
    bed.run();
    assert!(breaker_is_tripped(&bed, "CB_FUEL"));
    assert!(!bus_powered(&bed, "DC_1"));

    set_input(&mut bed, "OVERLOAD", false);
    bed.run();
    assert!(!breaker_is_tripped(&bed, "CB_FUEL"));
    assert!(bus_powered(&bed, "DC_1"));
}

// ---------------------------------------------------------------------------
// 3. Consumer demand accounting
// ---------------------------------------------------------------------------

fn consumer_on_contacted_bus_net() -> PowerNetSpec {
    PowerNetSpec::builder()
        .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
        .generator("GEN1")
        .contactor("GEN_CONT", RelayLogic::Instant, input("GEN_CONT_CLOSE"))
        .wire("GEN1", "GEN_CONT")
        .wire("GEN_CONT", "AC_1")
        .consumer("FUEL_PUMP", "AC_1", 230.)
        .build()
}

#[test]
fn consumer_books_demand_to_the_powering_origin() {
    let mut bed = bed_with(consumer_on_contacted_bus_net());

    set_input(&mut bed, "GEN_CONT_CLOSE", true);
    bed.run();

    assert!(bus_powered(&bed, "AC_1"));
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(230.),
        "the closed contactor books the demand against the generator origin"
    );
}

#[test]
fn consumer_on_unpowered_bus_books_nothing() {
    let mut bed = bed_with(consumer_on_contacted_bus_net());

    // Guard input unset => contactor open => bus unpowered.
    bed.run();

    assert!(!bus_powered(&bed, "AC_1"));
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(0.),
        "an unpowered bus must not book any demand"
    );
}

#[test]
fn set_consumer_demand_overrides_declared_demand() {
    let mut bed = bed_with(consumer_on_contacted_bus_net());

    set_input(&mut bed, "GEN_CONT_CLOSE", true);
    bed.run();
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(230.)
    );

    set_demand(&mut bed, "FUEL_PUMP", 460.);
    bed.run();
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(460.),
        "the override replaces the declared demand for subsequent ticks"
    );
}

// ---------------------------------------------------------------------------
// 4. Two generators joined by a bus tie
// ---------------------------------------------------------------------------

#[test]
fn closed_bus_tie_merges_potential_origins() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .bus("AC_2", ElectricalBusType::AlternatingCurrent(2))
            .generator("GEN1")
            .generator("GEN2")
            .contactor("TIE", RelayLogic::Instant, input("TIE_CLOSE"))
            .wire("GEN1", "AC_1")
            .wire("GEN2", "AC_2")
            .wire("AC_1", "TIE")
            .wire("TIE", "AC_2")
            .consumer("PUMP", "AC_2", 200.)
            .build(),
    );

    // Open tie: each bus runs on its own generator; the AC_2 load is booked
    // entirely against GEN2.
    set_input(&mut bed, "TIE_CLOSE", false);
    bed.run();
    assert!(bus_powered(&bed, "AC_1"));
    assert!(bus_powered(&bed, "AC_2"));
    assert!(!contactor_is_closed(&bed, "TIE"));
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(0.)
    );
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(2)),
        Power::new::<watt>(200.)
    );

    // Closed tie: equal-potential generators merge origins; a consumer on bus
    // 2 now draws half its demand across the tie.
    set_input(&mut bed, "TIE_CLOSE", true);
    bed.run();
    assert!(contactor_is_closed(&bed, "TIE"));
    assert!(bus_powered(&bed, "AC_1"));
    assert!(bus_powered(&bed, "AC_2"));
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(100.),
        "GEN1 takes half the merged load"
    );
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(2)),
        Power::new::<watt>(100.),
        "GEN2 takes half the merged load"
    );
}

// ---------------------------------------------------------------------------
// 5. Transformer triple: GEN -> AC bus -> TR -> DC bus
// ---------------------------------------------------------------------------

#[test]
fn transformer_reoriginises_dc_consumption_and_loads_its_ac_input() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .bus("DC_1", ElectricalBusType::DirectCurrent(1))
            .generator("GEN1")
            .wire("GEN1", "AC_1")
            // The wire into the transformer input is declared before the
            // transformer element, as the engine requires.
            .wire("AC_1", "TR")
            .transformer("TR")
            .wire("TR", "DC_1")
            .consumer("AVIONICS", "DC_1", 120.)
            .build(),
    );

    bed.run();

    assert!(bus_powered(&bed, "AC_1"));
    assert!(
        bus_powered(&bed, "DC_1"),
        "the TR output energises the DC bus"
    );

    // The DC-side consumer books against the transformer origin, not the
    // generator that actually energises the transformer input.
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::TransformerRectifier(1)),
        Power::new::<watt>(120.)
    );
    // The fake TR books its load back on its input (as TransformerRectifier
    // does), so the AC-side consumption is attributable to the generator.
    assert_eq!(
        consumption_of(&bed, PotentialOrigin::EngineGenerator(1)),
        Power::new::<watt>(120.)
    );
}

// ---------------------------------------------------------------------------
// 6. Bus failures
// ---------------------------------------------------------------------------

#[test]
fn failed_bus_becomes_non_conductive_and_drops_downstream_buses() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .bus("AC_2", ElectricalBusType::AlternatingCurrent(2))
            .generator("GEN1")
            .wire("GEN1", "AC_1")
            .wire("AC_1", "AC_2")
            .build(),
    );

    bed.run();
    assert!(bus_powered(&bed, "AC_1"));
    assert!(bus_powered(&bed, "AC_2"));

    bed.fail(FailureType::ElectricalBus(
        ElectricalBusType::AlternatingCurrent(1),
    ));
    bed.run();
    assert!(!bus_powered(&bed, "AC_1"), "a failed bus is non-conductive");
    assert!(
        !bus_powered(&bed, "AC_2"),
        "the bus fed from the failed bus loses power"
    );

    bed.unfail(FailureType::ElectricalBus(
        ElectricalBusType::AlternatingCurrent(1),
    ));
    bed.run();
    assert!(bus_powered(&bed, "AC_1"));
    assert!(bus_powered(&bed, "AC_2"));
}

// ---------------------------------------------------------------------------
// 7. Simulator variable exports
// ---------------------------------------------------------------------------

#[test]
fn exports_simvars_for_buses_contactors_and_breakers() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .generator("GEN1")
            .contactor("MAIN", RelayLogic::Instant, Expr::always(true))
            .circuit_breaker("FUEL", Expr::always(false))
            .wire("GEN1", "MAIN")
            .wire("MAIN", "FUEL")
            .wire("FUEL", "AC_1")
            .build(),
    );

    assert!(bed.contains_variable_with_name("ELEC_AC_1_BUS_IS_POWERED"));
    assert!(bed.contains_variable_with_name("ELEC_CONTACTOR_MAIN_IS_CLOSED"));
    assert!(bed.contains_variable_with_name("ELEC_BREAKER_FUEL_IS_TRIPPED"));

    bed.run();

    assert!(
        ReadByName::<SimulationTestBed<NetTestAircraft>, bool>::read_by_name(
            &mut bed,
            "ELEC_AC_1_BUS_IS_POWERED"
        )
    );
    assert!(
        ReadByName::<SimulationTestBed<NetTestAircraft>, bool>::read_by_name(
            &mut bed,
            "ELEC_CONTACTOR_MAIN_IS_CLOSED"
        )
    );
    assert!(
        !ReadByName::<SimulationTestBed<NetTestAircraft>, bool>::read_by_name(
            &mut bed,
            "ELEC_BREAKER_FUEL_IS_TRIPPED"
        )
    );

    trip(&mut bed, "FUEL", true);
    bed.run();

    assert!(
        ReadByName::<SimulationTestBed<NetTestAircraft>, bool>::read_by_name(
            &mut bed,
            "ELEC_BREAKER_FUEL_IS_TRIPPED"
        )
    );
    assert!(
        !ReadByName::<SimulationTestBed<NetTestAircraft>, bool>::read_by_name(
            &mut bed,
            "ELEC_AC_1_BUS_IS_POWERED"
        ),
        "the bus downstream of the tripped breaker exports as unpowered"
    );
}

// ---------------------------------------------------------------------------
// 8. Unbound generator port
// ---------------------------------------------------------------------------

#[test]
fn unbound_generator_port_leaves_network_wired_but_unpowered() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .generator("GEN1")
            .contactor("GEN_CONT", RelayLogic::Instant, source("GEN1").powered())
            .wire("GEN1", "GEN_CONT")
            .wire("GEN_CONT", "AC_1")
            .build(),
    );

    set_bind_gen1(&mut bed, false);
    bed.run();

    // The wiring pass completes without the device: the generator port stays
    // unresolved, its guard reads as unpowered, and the bus is unpowered.
    assert!(!contactor_is_closed(&bed, "GEN_CONT"));
    assert!(!bus_powered(&bed, "AC_1"));
}

// ---------------------------------------------------------------------------
// Guard language over the live graph
// ---------------------------------------------------------------------------

#[test]
fn guards_observe_elements_resolved_earlier() {
    let mut bed = bed_with(
        PowerNetSpec::builder()
            .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
            .bus("AC_2", ElectricalBusType::AlternatingCurrent(2))
            .bus("AC_3", ElectricalBusType::AlternatingCurrent(3))
            .bus("AC_4", ElectricalBusType::AlternatingCurrent(4))
            .generator("GEN1")
            // Declared first, so later guards may observe breaker_closed.
            .circuit_breaker("CB1", input("TRIP"))
            // Declared after CB1, so breaker_closed("CB1") resolves here.
            .contactor(
                "C",
                RelayLogic::Instant,
                Expr::all([
                    source("GEN1").powered(),
                    breaker_closed("CB1"),
                    input("INHIBIT").not(),
                ]),
            )
            // Declared after C, so contactor_closed("C") and the powered
            // state of AC_3 (fed through C) both resolve here.
            .contactor(
                "D",
                RelayLogic::Instant,
                Expr::any([
                    contactor_closed("C"),
                    bus("AC_3").powered(),
                    input("FORCE_D"),
                ]),
            )
            .wire("GEN1", "AC_1")
            .wire("AC_1", "CB1")
            .wire("CB1", "AC_2")
            .wire("AC_2", "C")
            .wire("C", "AC_3")
            .wire("AC_1", "D")
            .wire("D", "AC_4")
            .build(),
    );

    // All clear: CB1 closed, C sees a powered source plus a closed breaker,
    // D sees C closed.
    bed.run();
    assert!(bus_powered(&bed, "AC_3"));
    assert!(bus_powered(&bed, "AC_4"));

    // Tripping CB1 opens C (breaker_closed guard fails) and D in turn.
    set_input(&mut bed, "TRIP", true);
    bed.run();
    assert!(bus_powered(&bed, "AC_1"), "the failed side of CB1 stays on");
    assert!(!bus_powered(&bed, "AC_2"));
    assert!(!contactor_is_closed(&bed, "C"));
    assert!(!bus_powered(&bed, "AC_3"));
    assert!(!contactor_is_closed(&bed, "D"));
    assert!(!bus_powered(&bed, "AC_4"));

    // The `or` term in D's guard closes it even while C stays open.
    set_input(&mut bed, "FORCE_D", true);
    bed.run();
    assert!(!contactor_is_closed(&bed, "C"));
    assert!(contactor_is_closed(&bed, "D"));
    assert!(bus_powered(&bed, "AC_4"));

    // Closing CB1 closes C again; the `not` term in C's guard then inhibits it.
    set_input(&mut bed, "TRIP", false);
    set_input(&mut bed, "FORCE_D", false);
    bed.run();
    assert!(contactor_is_closed(&bed, "C"));
    assert!(bus_powered(&bed, "AC_3"));

    set_input(&mut bed, "INHIBIT", true);
    bed.run();
    assert!(
        !contactor_is_closed(&bed, "C"),
        "not(input(INHIBIT)) drops C"
    );
    assert!(!bus_powered(&bed, "AC_3"));
}
