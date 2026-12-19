// SPDX-License-Identifier: GPL-3.0-or-later
// Reference sequences and fixed measurement vectors, with no plant.
#include "FlightController.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using namespace opentriplex;
namespace
{
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr Microseconds dt = FlightController::period_us;
constexpr unsigned dwell = RotorDirector::stabilization_samples;
Actuators hover()
{
    Actuators a{};
    a.thrust_newtons.fill(aircraft.mass_kg * F11_G / 6.);
    return a;
}

FlightPlan route()
{
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60.};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4200., .height_m = 12.};
    plan.rotor.departure = HoverDeparture{.initial_height_m = 12.};
    plan.rotor.arrival =
        HoverArrival{.surface_height_m = 2., .final_clearance_m = 4., .escape_height_m = 20.};
    return plan;
}

OtPlan compiled()
{
    OtRoute geometry{};
    OtPlan plan{};
    assert(route().geometry(geometry) && ot_plan(&geometry, &plan) == OT_PLAN_OK);
    return plan;
}

SensorFrame fixed(FrameNumber number, RotorAction command, bool arrival = false)
{
    SensorFrame frame{.number = number, .release_us = number * dt, .rotor = {number, command}};
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.frame = number;
        lane.navigation.time_us = lane.readback_time_us = lane.air.time_us = frame.release_us;
        lane.navigation.position_m = {.north = arrival ? 4200. : 0., .down = -12.};
        lane.air.density_kg_m3 = 1.225;
        lane.measured = hover();
        if (arrival)
            lane.navigation.clearance = GroundClearance{frame.release_us, 10.};
    }
    return frame;
}

void validation()
{
    FlightController controller;
    auto configure = [&](FlightPlan plan) {
        return controller.start(aircraft, plan, hover(), 0, 0);
    };
    auto invalid = route();
    invalid.rotor.departure->initial_height_m = 13.;
    assert(configure(invalid) == StartStatus::InvalidProcedure);
    invalid = route();
    invalid.rotor.arrival->surface_height_m = NAN;
    assert(configure(invalid) == StartStatus::InvalidProcedure);
    invalid = route();
    invalid.rotor.arrival->final_clearance_m = 2.99;
    assert(configure(invalid) == StartStatus::InvalidProcedure);
    invalid = route();
    invalid.rotor.arrival->escape_height_m = 13.99;
    assert(configure(invalid) == StartStatus::InvalidProcedure);
    assert(!controller.active() && configure(route()) == StartStatus::Ready);
}

void departure_through_controller()
{
    FlightController c;
    assert(c.start(aircraft, route(), hover(), 0, 0) == StartStatus::Ready);
    FlightOutput out{};
    for (unsigned k = 0; k <= dwell; ++k) {
        auto sample = fixed(k, RotorAction::Depart);
        if (k == 1)
            for (auto& lane : sample.lanes)
                lane.readback_time_us = 0;
        assert(c.update(sample, out).accepted());
        assert(out.mode == OT_ROTOR && out.target_ground_speed_mps == 0.);
        assert(out.rotor.has(RotorReason::RenewDeparture));
        if (k == dwell - 1)
            assert(out.rotor.phase == RotorPhase::DepartureHold);
    }
    assert(out.rotor.phase == RotorPhase::Ready);
    assert(c.update(fixed(dwell + 1, RotorAction::Hold), out).accepted());
    // The first rejected attempt cannot consume the release edge.
    auto release = fixed(dwell + 2, RotorAction::Depart);
    release.lanes[0].navigation.position_m.east = 2.;
    release.lanes[1].navigation.position_m.east = -2.;
    assert(!c.update(release, out).accepted());
    assert(c.expected_frame() == dwell + 2 && out.rotor.phase == RotorPhase::Ready);
    assert(c.update(fixed(dwell + 2, RotorAction::Depart), out).accepted());
    assert(out.rotor.phase == RotorPhase::OnRoute && out.rotor.evidence_lanes == 7u);
    assert(out.mode == OT_ACCELERATE && out.target_ground_speed_mps == 0.);
    assert(c.update(fixed(dwell + 3, RotorAction::Hold), out).accepted());
    assert(out.target_ground_speed_mps > 0.);
}

void climb_and_arrest()
{
    auto plan = route();
    plan.rotor.departure->initial_height_m = 11.9;
    FlightController c;
    assert(c.start(aircraft, plan, hover(), 0, 0) == StartStatus::Ready);
    FlightOutput output{};
    for (unsigned k = 0; k < dwell; ++k)
        assert(c.update(fixed(k, RotorAction::Climb), output).accepted());
    assert(output.rotor.phase == RotorPhase::Climbing);
    assert(std::abs(output.target_climb_mps - .0025) < 1.e-10);
    assert(output.target_height_m > 11.9 && output.target_ground_speed_mps == 0.);
    auto expired = fixed(dwell, RotorAction::Climb);
    expired.rotor.issued_frame = dwell - RotorDirector::command_lifetime_frames - 1u;
    assert(c.update(expired, output).accepted());
    assert(output.rotor.has(RotorReason::ExpiredCommand) && output.target_climb_mps == 0.);
    auto abort = fixed(dwell + 1, RotorAction::Climb);
    abort.request_return = true;
    assert(c.update(abort, output).accepted());
    assert(c.update(fixed(dwell + 2, RotorAction::Depart), output).accepted());
    assert(output.rotor.phase == RotorPhase::DepartureAborted && output.mode == OT_ROTOR);
}

struct Arrival {
    RotorDirector director{};
    F11RotorReference ref{};
    RotorReport report{};
    F11PilotOutput accepted{.votes = 7u};

    Arrival()
    {
        auto config = route().rotor;
        config.departure.reset();
        assert(director.start(config, compiled()));
        accepted.target = {
            .request = {.intent = OT_VERTICAL, .path = {.kind = OT_LINE, .north = 4200.}},
            .phase = OT_HOLD,
            .altitude = 12.};
    }
    void tick(SensorFrame frame)
    {
        assert(director.prepare(frame, 7u, ref, report));
        accepted.frame = frame.number;
        director.observe(accepted);
    }
    void descend()
    {
        director.observe(accepted);
        for (unsigned i = 0; i < dwell; ++i)
            tick(fixed(i, RotorAction::Descend, true));
        assert(report.phase == RotorPhase::Descending && report.clearance_lanes == 7);
        assert(ref.stage == F11_TERMINAL_HOLD && ref.climb_mps < 0.);
    }
};

void approach_gates()
{
    Arrival flight;
    flight.accepted.action.wing.mode = OT_DECELERATE;
    flight.director.observe(flight.accepted);
    assert(flight.director.phase() == RotorPhase::OnRoute);
    flight.accepted.action.wing.mode = OT_ROTOR;
    flight.director.observe(flight.accepted);
    assert(flight.director.phase() == RotorPhase::ArrivalHold);
    for (unsigned k = 0; k < dwell; ++k) {
        auto sample = fixed(k, RotorAction::Descend, true);
        sample.lanes[0].navigation.clearance.reset();
        sample.lanes[1].navigation.clearance->time_us -= RotorDirector::max_range_age_us + 1u;
        flight.tick(sample);
    }
    assert(flight.report.phase == RotorPhase::ArrivalHold && flight.ref.climb_mps == 0.);
    assert(flight.report.has(RotorReason::GroundReference));
    auto sample = fixed(dwell, RotorAction::Descend, true);
    sample.lanes[0].navigation.clearance->vertical_m = 10.5;
    flight.tick(sample);
    assert(flight.report.phase == RotorPhase::Descending && flight.ref.evidence == 6u);
    assert(flight.report.range_lanes == 6u);
    sample = fixed(dwell + 1, RotorAction::Descend, true);
    for (auto& lane : sample.lanes) {
        lane.navigation.clearance->time_us -= dt;
        lane.navigation.clearance->vertical_m = 10.1;
    }
    flight.tick(sample);
    assert(flight.report.phase == RotorPhase::GoAround && !flight.report.clearance_lanes);
    assert(flight.report.has(RotorReason::GroundReference));
    flight.tick(fixed(dwell + 2, RotorAction::Descend, true));
    assert(flight.report.phase == RotorPhase::GoAround && flight.ref.climb_mps > 0.);
}

void early_return_and_escape()
{
    Arrival restricted;
    restricted.accepted.target.approach.flags =
        OT_APPROACH_MONITORING | OT_APPROACH_ACTIVE | OT_APPROACH_RESTRICTED;
    restricted.director.observe(restricted.accepted);
    assert(restricted.director.phase() == RotorPhase::DivertedHold);
    Arrival late;
    late.director.observe(late.accepted);
    assert(late.director.phase() == RotorPhase::ArrivalHold);
    late.accepted.target.approach = restricted.accepted.target.approach;
    late.director.observe(late.accepted);
    late.tick(fixed(0, RotorAction::Descend, true));
    assert(late.report.phase == RotorPhase::DivertedHold && !late.report.clearance_lanes);
    Arrival lowering;
    lowering.descend();
    lowering.accepted.target.approach = restricted.accepted.target.approach;
    lowering.director.observe(lowering.accepted);
    lowering.tick(fixed(dwell, RotorAction::Descend, true));
    assert(lowering.report.phase == RotorPhase::GoAround && !lowering.report.clearance_lanes);
    Arrival diverted;
    diverted.accepted.target.request.path.north = 4199.;
    diverted.director.observe(diverted.accepted);
    diverted.tick(fixed(0u, RotorAction::Descend, true));
    assert(diverted.report.phase == RotorPhase::DivertedHold &&
           diverted.ref.stage == F11_ROUTE_REFERENCE);
    Arrival explicit_go;
    explicit_go.descend();
    explicit_go.tick(fixed(dwell, RotorAction::GoAround, true));
    assert(explicit_go.report.phase == RotorPhase::GoAround);
    assert(explicit_go.report.has(RotorReason::EscapeRequested));
    Arrival tracking;
    tracking.descend();
    auto outside = fixed(dwell, RotorAction::Descend, true);
    outside.lanes[0].navigation.position_m.east = 4.;
    outside.lanes[1].navigation.velocity_mps.east = 2.;
    tracking.tick(outside);
    assert(tracking.report.phase == RotorPhase::GoAround &&
           tracking.report.has(RotorReason::Tracking));
}

void evidence_must_cover_vote()
{
    F11Pilot pilot{};
    OtRoute plan{};
    assert(route().geometry(plan));
    F11Actuators previous{};
    for (double& thrust : previous.thrust)
        thrust = aircraft.mass_kg * F11_G / 6.;
    assert(f11_pilot_init(&pilot, &plan, &previous, 0) == OT_PLAN_OK);
    F11PilotInput input{.valid = 7,
                        .rotor = {.stage = F11_DEPARTURE_HOLD, .evidence = 3, .height_m = 12.}};
    for (auto& m : input.lane) {
        m.feedback = previous;
        m.nav.p[2] = -12.;
        m.nav.q[0] = 1.;
        m.mass = aircraft.mass_kg;
        m.density = 1.225;
        m.winding = .5;
    }
    input.lane[0].nav.p[1] = 1.;
    F11PilotOutput out{.frame = 77u};
    assert(f11_pilot_step(&pilot, &input, &out) == F11_PILOT_CONSENSUS);
    assert(out.frame == 77u && pilot.next == 0u);
    input.rotor.evidence = 6u;
    assert(f11_pilot_step(&pilot, &input, &out) == F11_PILOT_OK);
    assert(out.votes == 6u && out.action.wing.mode == OT_ROTOR);
}

void reference_capture()
{
    // The fixed observation lies inside the stable band at both ends.
    // Check reference limits and exact capture without a vehicle model.
    RotorDirector climb, lower;
    auto profile = route().rotor;
    profile.departure->initial_height_m = 11.99;
    assert(climb.start(profile, compiled()));
    profile.departure.reset();
    profile.arrival->final_clearance_m = 9.99;
    assert(lower.start(profile, compiled()));
    Arrival accepted;
    lower.observe(accepted.accepted);
    RotorReport up{}, down{};
    for (unsigned i = 0; i < 120; ++i) {
        F11RotorReference a{}, b{};
        assert(climb.prepare(fixed(i, RotorAction::Climb), 7u, a, up));
        assert(lower.prepare(fixed(i, RotorAction::Descend, true), 7u, b, down));
        assert(std::abs(a.acceleration_mps2) <= .5 && std::abs(b.acceleration_mps2) <= .5);
        assert(a.height_m <= 12. + 1.e-6 && b.height_m >= 11.99 - 1.e-6);
    }
    assert(up.phase == RotorPhase::Ready && up.reference_height_m == 12.);
    assert(down.phase == RotorPhase::FinalHover && down.reference_height_m == 11.99);
}
} // namespace

int main()
{
    validation();
    departure_through_controller();
    climb_and_arrest();
    approach_gates();
    early_return_and_escape();
    evidence_must_cover_vote();
    reference_capture();
}
