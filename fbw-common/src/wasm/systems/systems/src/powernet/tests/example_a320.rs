//! An A320-style AC distribution reference network described in the
//! declarative `powernet` language, plus scenario tests driving it through a
//! [`SimulationTestBed`].
//!
//! Fidelity reference: `A320AcEssFeedContactors` in
//! `a320_systems/src/electrical/alternating_current.rs`. The real aircraft
//! shares a single `DelayedTrueLogicGate` (timed on "AC 1 lost") between its
//! two AC ESS feed contactors:
//!
//! * 3XC1 closes when AC 1 is powered, ESS FEED is NORM and the 3 s gate has
//!   not timed;
//! * 3XC2 closes when AC 2 is powered and (the gate has timed **or** ESS FEED
//!   is in ALTN).
//!
//! The declarative model expresses the same behaviour without a shared gate:
//! 3XC2 is split into two contactors — `3XC2_TRANSFER` (a `DelayedTrue(3 s)`
//! relay closing when AC 2 is powered, AC 1 is lost and ESS FEED is NORM) and
//! `3XC2_ALTN` (instant, closes as soon as ESS FEED leaves NORM) — so each
//! timed condition lives on the contactor it delays. The `!gate` term of the
//! real 3XC1 guard needs no counterpart: when AC 1 is lost, `bus("AC_1")
//! .powered()` already opens 3XC1, exactly as in the hand-written logic.

use std::ops::Not;
use std::time::Duration;

use uom::si::{f64::*, power::watt};

use crate::{
    electrical::{test::TestElectricitySource, Electricity},
    powernet::{
        expr::{bus, input, source, Expr},
        relay::RelayLogic,
        PowerNet, PowerNetBinding, PowerNetSpec,
    },
    shared::{ElectricalBusType, PotentialOrigin, PowerConsumptionReport},
    simulation::{
        test::{SimulationTestBed, TestBed},
        Aircraft, InitContext, SimulationElement, SimulationElementVisitor, UpdateContext,
    },
};

const AC_ESS_LOAD_WATTS: f64 = 100.;

/// The reference network description. Declaration order is evaluation order:
/// the generator feed contactors are evaluated — and their wires emitted —
/// before the AC ESS feed contactors read AC 1 / AC 2, mirroring the
/// hand-written wiring sequence.
fn reference_network() -> PowerNetSpec {
    PowerNetSpec::builder()
        .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
        .bus("AC_2", ElectricalBusType::AlternatingCurrent(2))
        .bus("AC_ESS", ElectricalBusType::AlternatingCurrentEssential)
        .generator("ENG_GEN_1")
        .generator("ENG_GEN_2")
        .generator("EMER_GEN")
        .contactor(
            "9XU1",
            RelayLogic::Instant,
            Expr::all([input("GEN1_PB_ON"), source("ENG_GEN_1").powered()]),
        )
        .contactor(
            "9XU2",
            RelayLogic::Instant,
            Expr::all([input("GEN2_PB_ON"), source("ENG_GEN_2").powered()]),
        )
        .contactor(
            "3XC1",
            RelayLogic::Instant,
            Expr::all([bus("AC_1").powered(), input("ESS_FEED_NORM")]),
        )
        .contactor(
            "3XC2_TRANSFER",
            RelayLogic::DelayedTrue(Duration::from_secs(3)),
            Expr::all([
                bus("AC_2").powered(),
                bus("AC_1").powered().not(),
                input("ESS_FEED_NORM"),
            ]),
        )
        .contactor(
            "3XC2_ALTN",
            RelayLogic::Instant,
            Expr::all([bus("AC_2").powered(), input("ESS_FEED_NORM").not()]),
        )
        .contactor(
            "2XE",
            RelayLogic::Instant,
            Expr::all([
                bus("AC_1").powered().not(),
                bus("AC_2").powered().not(),
                input("EMER_GEN_NORMAL"),
            ]),
        )
        .wire("ENG_GEN_1", "9XU1")
        .wire("9XU1", "AC_1")
        .wire("ENG_GEN_2", "9XU2")
        .wire("9XU2", "AC_2")
        .wire("AC_1", "3XC1")
        .wire("3XC1", "AC_ESS")
        .wire("AC_2", "3XC2_TRANSFER")
        .wire("3XC2_TRANSFER", "AC_ESS")
        .wire("AC_2", "3XC2_ALTN")
        .wire("3XC2_ALTN", "AC_ESS")
        .wire("EMER_GEN", "2XE")
        .wire("2XE", "AC_ESS")
        .consumer("AC_ESS_LOAD", "AC_ESS", AC_ESS_LOAD_WATTS)
        .build()
}

/// Aircraft for the test bed: the declarative network bound to three
/// [`TestElectricitySource`] generators, with the external boolean signals an
/// owner would push in each tick (generator pushbuttons, ESS FEED selector,
/// emergency generator availability).
struct A320ReferenceNetworkTestAircraft {
    net: PowerNet,
    eng_gen_1: TestElectricitySource,
    eng_gen_2: TestElectricitySource,
    emer_gen: TestElectricitySource,
    gen1_pb_on: bool,
    gen2_pb_on: bool,
    ess_feed_norm: bool,
    emer_gen_normal: bool,
}

impl A320ReferenceNetworkTestAircraft {
    /// Starts with both engine generators supplying their buses, generator
    /// pushbuttons on and ESS FEED in NORM.
    fn new(context: &mut InitContext) -> Self {
        Self {
            net: PowerNet::new(reference_network(), context),
            eng_gen_1: TestElectricitySource::powered(context, PotentialOrigin::EngineGenerator(1)),
            eng_gen_2: TestElectricitySource::powered(context, PotentialOrigin::EngineGenerator(2)),
            emer_gen: TestElectricitySource::unpowered(
                context,
                PotentialOrigin::EmergencyGenerator,
            ),
            gen1_pb_on: true,
            gen2_pb_on: true,
            ess_feed_norm: true,
            emer_gen_normal: false,
        }
    }

    fn set_engine_generator_powered(&mut self, engine: usize, powered: bool) {
        let source = match engine {
            1 => &mut self.eng_gen_1,
            2 => &mut self.eng_gen_2,
            _ => panic!("unknown engine generator {engine}"),
        };
        if powered {
            source.power();
        } else {
            source.unpower();
        }
    }

    fn set_ess_feed_norm(&mut self, norm: bool) {
        self.ess_feed_norm = norm;
    }

    fn set_emergency_generator(&mut self, powered: bool, normal: bool) {
        if powered {
            self.emer_gen.power();
        } else {
            self.emer_gen.unpower();
        }
        self.emer_gen_normal = normal;
    }

    fn bus_powered(&self, bus_name: &str) -> bool {
        self.net.is_bus_powered(bus_name)
    }

    fn contactor_closed(&self, contactor_name: &str) -> bool {
        self.net.is_contactor_closed(contactor_name)
    }
}

impl Aircraft for A320ReferenceNetworkTestAircraft {
    fn update_before_power_distribution(
        &mut self,
        context: &UpdateContext,
        electricity: &mut Electricity,
    ) {
        self.net.set_input("GEN1_PB_ON", self.gen1_pb_on);
        self.net.set_input("GEN2_PB_ON", self.gen2_pb_on);
        self.net.set_input("ESS_FEED_NORM", self.ess_feed_norm);
        self.net.set_input("EMER_GEN_NORMAL", self.emer_gen_normal);

        let binding = PowerNetBinding::new()
            .with_source("ENG_GEN_1", &self.eng_gen_1)
            .with_source("ENG_GEN_2", &self.eng_gen_2)
            .with_source("EMER_GEN", &self.emer_gen);
        self.net.wire(context, electricity, &binding);
    }
}

impl SimulationElement for A320ReferenceNetworkTestAircraft {
    fn accept<T: SimulationElementVisitor>(&mut self, visitor: &mut T) {
        self.net.accept(visitor);
        visitor.visit(self);
    }
}

/// A test bed warmed up with both engine generators supplying the network.
fn running_test_bed() -> SimulationTestBed<A320ReferenceNetworkTestAircraft> {
    let mut test_bed = SimulationTestBed::new(A320ReferenceNetworkTestAircraft::new);
    test_bed.run();
    test_bed
}

fn consumption_of(
    test_bed: &SimulationTestBed<A320ReferenceNetworkTestAircraft>,
    origin: PotentialOrigin,
) -> Power {
    test_bed.query_elec(|_, electricity| electricity.total_consumption_of(origin))
}

fn ac_ess_load() -> Power {
    Power::new::<watt>(AC_ESS_LOAD_WATTS)
}

fn no_consumption() -> Power {
    Power::new::<watt>(0.)
}

#[test]
fn both_generators_energise_their_buses_with_ac_ess_fed_from_ac_1() {
    let test_bed = running_test_bed();

    assert!(test_bed.query(|a| a.bus_powered("AC_1")));
    assert!(test_bed.query(|a| a.bus_powered("AC_2")));
    assert!(test_bed.query(|a| a.bus_powered("AC_ESS")));

    assert!(test_bed.query(|a| a.contactor_closed("9XU1")));
    assert!(test_bed.query(|a| a.contactor_closed("9XU2")));
    assert!(test_bed.query(|a| a.contactor_closed("3XC1")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_ALTN")));
    assert!(!test_bed.query(|a| a.contactor_closed("2XE")));

    // AC ESS is fed through 3XC1, so its load is booked against engine
    // generator 1 only.
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(1)),
        ac_ess_load()
    );
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(2)),
        no_consumption()
    );
}

#[test]
fn ac_ess_transfers_to_ac_2_three_seconds_after_ac_1_is_lost() {
    let mut test_bed = running_test_bed();

    test_bed.command(|a| a.set_engine_generator_powered(1, false));

    // One second after AC 1 was lost: 3XC1 opened instantly, the transfer
    // gate has not timed yet, so AC ESS sits unpowered momentarily.
    test_bed.run();
    assert!(!test_bed.query(|a| a.bus_powered("AC_1")));
    assert!(test_bed.query(|a| a.bus_powered("AC_2")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC1")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));
    assert!(!test_bed.query(|a| a.bus_powered("AC_ESS")));

    // Two more ticks: the guard has now held for 3 s and the transfer
    // contactor closes.
    test_bed.run_iterations_with_delta(2, Duration::from_secs(1));
    assert!(test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));
    assert!(test_bed.query(|a| a.bus_powered("AC_ESS")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC1")));

    // The AC ESS load is now booked against engine generator 2.
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(2)),
        ac_ess_load()
    );
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(1)),
        no_consumption()
    );
}

#[test]
fn ac_ess_returns_to_ac_1_immediately_when_ac_1_is_restored() {
    let mut test_bed = running_test_bed();

    test_bed.command(|a| a.set_engine_generator_powered(1, false));
    test_bed.run_iterations_with_delta(3, Duration::from_secs(1));
    assert!(test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));

    test_bed.command(|a| a.set_engine_generator_powered(1, true));
    test_bed.run();

    // One tick after restoration: 3XC1 reclosed and the transfer contactor
    // dropped instantly (DelayedTrue opens without delay).
    assert!(test_bed.query(|a| a.contactor_closed("3XC1")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));
    assert!(test_bed.query(|a| a.bus_powered("AC_ESS")));

    // AC ESS demand is back on engine generator 1.
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(1)),
        ac_ess_load()
    );
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(2)),
        no_consumption()
    );
}

#[test]
fn ac_ess_is_fed_from_ac_2_immediately_in_altn_position() {
    let mut test_bed = running_test_bed();

    test_bed.command(|a| a.set_ess_feed_norm(false));
    test_bed.run();

    // The NORM contactor opens and the ALTN contactor closes on the same
    // tick; the delayed transfer never engages.
    assert!(!test_bed.query(|a| a.contactor_closed("3XC1")));
    assert!(test_bed.query(|a| a.contactor_closed("3XC2_ALTN")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));
    assert!(test_bed.query(|a| a.bus_powered("AC_ESS")));

    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(2)),
        ac_ess_load()
    );
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(1)),
        no_consumption()
    );
}

#[test]
fn emergency_generator_supplies_ac_ess_when_both_engine_generators_are_lost() {
    let mut test_bed = running_test_bed();

    test_bed.command(|a| {
        a.set_engine_generator_powered(1, false);
        a.set_engine_generator_powered(2, false);
        a.set_emergency_generator(true, true);
    });
    test_bed.run();

    assert!(test_bed.query(|a| a.contactor_closed("2XE")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC1")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_ALTN")));
    assert!(!test_bed.query(|a| a.contactor_closed("3XC2_TRANSFER")));
    assert!(test_bed.query(|a| a.bus_powered("AC_ESS")));
    assert!(!test_bed.query(|a| a.bus_powered("AC_1")));
    assert!(!test_bed.query(|a| a.bus_powered("AC_2")));

    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EmergencyGenerator),
        ac_ess_load()
    );
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(1)),
        no_consumption()
    );
    assert_eq!(
        consumption_of(&test_bed, PotentialOrigin::EngineGenerator(2)),
        no_consumption()
    );
}

#[test]
fn exports_bus_and_contactor_state_to_the_simulator() {
    let test_bed = running_test_bed();

    assert!(test_bed.contains_variable_with_name("ELEC_AC_1_BUS_IS_POWERED"));
    assert!(test_bed.contains_variable_with_name("ELEC_AC_2_BUS_IS_POWERED"));
    assert!(test_bed.contains_variable_with_name("ELEC_AC_ESS_BUS_IS_POWERED"));
    assert!(test_bed.contains_variable_with_name("ELEC_CONTACTOR_3XC1_IS_CLOSED"));
    assert!(test_bed.contains_variable_with_name("ELEC_CONTACTOR_3XC2_TRANSFER_IS_CLOSED"));
    assert!(test_bed.contains_variable_with_name("ELEC_CONTACTOR_3XC2_ALTN_IS_CLOSED"));
    assert!(test_bed.contains_variable_with_name("ELEC_CONTACTOR_2XE_IS_CLOSED"));
}
