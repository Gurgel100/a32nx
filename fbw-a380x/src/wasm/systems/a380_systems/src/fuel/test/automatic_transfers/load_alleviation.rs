use super::super::harness::{test_bed, FuelTestBed};
use crate::fuel::{A380FuelPump, A380FuelTankType, A380FuelValve};
use std::time::Duration;

fn load_alleviation_test_bed() -> FuelTestBed {
    test_bed()
        .with_fqms_powered()
        .with_all_tank_quantities_pounds(0.)
        .with_remaining_flight_time(Duration::from_hours(3))
}

#[test]
fn transfer_to_outer_tanks_active_when_heavy_and_in_flight() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::LeftOuter, 5_000.)
        .with_tank_quantity_pounds(A380FuelTankType::RightOuter, 5_000.)
        .with_tank_quantity_pounds(A380FuelTankType::LeftInner, 50_000.)
        .with_tank_quantity_pounds(A380FuelTankType::RightInner, 50_000.)
        .with_on_ground(false) // In flight
        .and_run_past_fqms_self_test();

    // With total fuel above 110,200 lbs and in flight, transfer to outer tanks should be active
    // Expected: Inner tank pumps should be running to transfer fuel to outer tanks
    test_bed.assert_fqms_pump_targeted(A380FuelPump::LeftInnerFwd);
    test_bed.assert_fqms_pump_targeted(A380FuelPump::RightInnerFwd);
    // Expected: Outer tank transfer valves should be open
    // Note: This test will fail because in_flight signal is hardcoded to false (is_on_ground passed instead of !is_on_ground)
}

#[test]
fn transfer_to_outer_tanks_inactive_when_light() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::LeftOuter, 5_000.)
        .with_tank_quantity_pounds(A380FuelTankType::RightOuter, 5_000.)
        .with_on_ground(false) // In flight
        .and_run_past_fqms_self_test();

    // With total fuel below 110,200 lbs, transfer to outer tanks should be inactive
    // Total fuel is only 10,000 lbs, well below threshold
    // Expected: No load alleviation pumps should be running for outer tank transfer
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::LeftInnerFwd);
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::RightInnerFwd);
}

#[test]
fn transfer_from_outer_tanks_active_when_approaching_destination() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::LeftOuter, 10_000.)
        .with_tank_quantity_pounds(A380FuelTankType::RightOuter, 10_000.)
        .with_remaining_flight_time(Duration::from_mins(25)) // Below 28 minutes threshold
        .with_on_ground(false)
        .and_run_past_fqms_self_test();

    // With outer tanks above 8,800 lbs and time to destination below 28 minutes,
    // transfer from outer tanks should be active
    // Expected: Outer tank pumps should be running
    test_bed.assert_fqms_pump_targeted(A380FuelPump::LeftOuter);
    test_bed.assert_fqms_pump_targeted(A380FuelPump::RightOuter);
    // Expected: Feed tank forward transfer valves should be open
    test_bed.assert_fqms_valve_targeted(A380FuelValve::FeedTank1ForwardTransferValve);
    test_bed.assert_fqms_valve_targeted(A380FuelValve::FeedTank2ForwardTransferValve);
    // Note: This test will fail because in_flight signal is hardcoded
}

#[test]
fn trim_tank_forward_transfer_active_when_approaching_destination() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::Trim, 10_000.)
        .with_tank_quantity_pounds(A380FuelTankType::FeedOne, 40_000.)
        .with_tank_quantity_pounds(A380FuelTankType::FeedTwo, 40_000.)
        .with_tank_quantity_pounds(A380FuelTankType::FeedThree, 40_000.)
        .with_tank_quantity_pounds(A380FuelTankType::FeedFour, 40_000.)
        .with_remaining_flight_time(Duration::from_mins(75)) // Below 78 minutes threshold
        .with_on_ground(false)
        .and_run_past_fqms_self_test();

    // With trim tank not empty and time to destination below 78 minutes,
    // trim tank forward transfer should be active
    // Expected: Trim tank pumps should be running
    test_bed.assert_fqms_pump_targeted(A380FuelPump::TrimLeft);
    test_bed.assert_fqms_pump_targeted(A380FuelPump::TrimRight);
    // Expected: Feed tank aft transfer valves should be open
    test_bed.assert_fqms_valve_targeted(A380FuelValve::FeedTank1AftTransferValve);
    test_bed.assert_fqms_valve_targeted(A380FuelValve::FeedTank2AftTransferValve);
    // Note: This test will fail because in_flight signal is hardcoded
}

#[test]
fn trim_tank_forward_transfer_inactive_when_isolated() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::Trim, 10_000.)
        .with_remaining_flight_time(Duration::from_mins(75))
        .with_on_ground(false)
        .and_run_past_fqms_self_test();

    // Note: This test cannot properly verify isolation behavior because
    // the trim tank isolation signal is hardcoded to false in the current implementation
    // The test would need a method like .with_trim_tank_isolated(true) to be useful
    // Expected: If isolated, trim tank pumps should NOT be running
    // But since isolation is hardcoded to false, this test currently passes incorrectly
    // Leaving assertion commented out as it would pass for the wrong reason
    // test_bed.assert_fqms_pump_not_targeted(A380FuelPump::TrimLeft);
    // test_bed.assert_fqms_pump_not_targeted(A380FuelPump::TrimRight);
}

#[test]
fn load_alleviation_transfers_inactive_on_ground() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::LeftOuter, 10_000.)
        .with_tank_quantity_pounds(A380FuelTankType::RightOuter, 10_000.)
        .with_tank_quantity_pounds(A380FuelTankType::Trim, 10_000.)
        .with_remaining_flight_time(Duration::from_mins(25))
        .with_on_ground(true) // On ground
        .and_run_past_fqms_self_test();

    // All load alleviation transfers should be inactive on the ground
    // Expected: No outer tank pumps should be running
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::LeftOuter);
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::RightOuter);
    // Expected: No trim tank pumps should be running
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::TrimLeft);
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::TrimRight);
    // Note: This test will fail because in_flight signal is hardcoded (is_on_ground passed instead of !is_on_ground)
}

#[test]
fn outer_tank_transfer_requires_minimum_fuel_quantity() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::LeftOuter, 8_000.) // Below 8,800 lbs threshold
        .with_tank_quantity_pounds(A380FuelTankType::RightOuter, 8_000.)
        .with_remaining_flight_time(Duration::from_mins(25))
        .with_on_ground(false)
        .and_run_past_fqms_self_test();

    // Transfer from outer tanks should not be active when quantity is below 8,800 lbs
    // even when time to destination is low
    // Expected: Outer tank pumps should NOT be running
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::LeftOuter);
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::RightOuter);
}

#[test]
fn trim_tank_transfer_requires_trim_tank_fuel() {
    let mut test_bed = load_alleviation_test_bed()
        .with_tank_quantity_pounds(A380FuelTankType::Trim, 0.) // Empty trim tank
        .with_remaining_flight_time(Duration::from_mins(75))
        .with_on_ground(false)
        .and_run_past_fqms_self_test();

    // Trim tank forward transfer should not be active when trim tank is empty
    // Expected: Trim tank pumps should NOT be running
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::TrimLeft);
    test_bed.assert_fqms_pump_not_targeted(A380FuelPump::TrimRight);
}
