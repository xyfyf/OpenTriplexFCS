// SPDX-License-Identifier: GPL-3.0-or-later
// Only input admission, transaction boundaries and API semantics.
#include "FlightController.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using namespace opentriplex;

namespace
{
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr Microseconds period = FlightController::period_us;

Actuators hover()
{
    Actuators last{};
    last.thrust_newtons.fill(aircraft.mass_kg * F11_G / 6.);
    return last;
}

FlightPlan plan()
{
    FlightPlan route{};
    route.count = 2;
    route.cruise_ground_speed_mps = 60.;
    route.waypoints[0].height_m = 12.;
    route.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    return route;
}

SensorFrame frame(FrameNumber number, Microseconds now)
{
    SensorFrame f{.number = number, .release_us = now};
    for (auto& lane : f.lanes) {
        lane.qualified = true;
        lane.frame = number;
        lane.navigation.position_m.down = -12.;
        lane.navigation.time_us = now;
        lane.air.time_us = now;
        lane.air.density_kg_m3 = 1.225;
        lane.readback_time_us = now;
        lane.measured = hover();
    }
    return f;
}

void activation()
{
    FlightController controller;
    FlightOutput output{.frame = 45};
    const auto sample = frame(0, 0);
    assert(controller.update(sample, output).status == FrameStatus::Inactive);
    assert(output.frame == 45);
    Aircraft invalid = aircraft;
    invalid.center_of_gravity_m.right = std::numeric_limits<double>::quiet_NaN();
    assert(controller.start(invalid, plan(), hover(), 0, 0) == StartStatus::InvalidAircraft);
    auto route = plan();
    route.count = OT_MAX_FIXES + 1;
    assert(controller.start(aircraft, route, hover(), 0, 0) == StartStatus::InvalidRoute);
    auto previous = hover();
    previous.tilt_radians[0] = .5;
    assert(controller.start(aircraft, plan(), previous, 0, 0) == StartStatus::InvalidPublication);
    assert(!controller.active());
    assert(controller.start(aircraft, plan(), hover(), 0, 0) == StartStatus::Ready);
    assert(controller.start(aircraft, plan(), hover(), 0, 0) == StartStatus::AlreadyActive);
    assert(controller.update(sample, output).accepted());
    assert(output.voting_mask == 7 && !output.isolated_mask && output.target_height_m == 12.);
    assert(output.selected_lane < 3 && output.mode == OT_ACCELERATE);
    assert(output.wing.within_limits());
    auto invalid_report = output.wing;
    invalid_report.forecast_lift_ratio = invalid_report.lift_ratio + .01;
    assert(!invalid_report.within_limits());
    invalid_report = output.wing;
    invalid_report.airspeed_feedforward_mps2 = std::numeric_limits<double>::quiet_NaN();
    assert(!invalid_report.within_limits());
    invalid_report = output.wing;
    invalid_report.yaw_rate_rad_s = .12;
    assert(!invalid_report.within_limits());
    for (auto thrust : output.command.thrust_newtons)
        assert(thrust > 0. && thrust < 7000.);
    assert(controller.update(sample, output).status == FrameStatus::OutOfSequence);
    controller.reset();
    assert(!controller.active() && controller.expected_frame() == 0);
}

void qualification()
{
    FlightController controller;
    assert(controller.start(aircraft, plan(), hover(), 9, 50000) == StartStatus::Ready);
    FlightOutput output{};
    assert(controller.update(frame(9, 50000), output).accepted());
    const auto last = output.command.thrust_newtons;
    auto sample = frame(10, 55000);
    sample.lanes[0].navigation.time_us = 50000;
    sample.lanes[1].air.time_us = 49999;
    sample.lanes[2].readback_time_us = 49999;
    auto failed = controller.update(sample, output);
    assert(failed.status == FrameStatus::InsufficientSensors);
    assert(failed.lanes[0] == LaneHealth::RepeatedNavigation);
    assert(failed.lanes[1] == LaneHealth::ReversedAirData);
    assert(failed.lanes[2] == LaneHealth::ReversedReadback);
    assert(output.frame == 9 && output.command.thrust_newtons == last);
    assert(controller.expected_frame() == 10);

    // A retry of the same frame may hold slower bus data.
    sample.lanes[1].air.time_us = 50000;
    sample.lanes[2].readback_time_us = 50000;
    auto retry = controller.update(sample, output);
    assert(retry.accepted() && output.frame == 10 && output.voting_mask == 6);
    assert(retry.lanes[0] == LaneHealth::RepeatedNavigation);
    assert(output.isolated_mask == 1);
    sample = frame(11, 60000);
    sample.lanes[0].frame = 10;
    sample.lanes[1].readback_time_us = 60001;
    sample.lanes[2].air.time_us = 34999;
    failed = controller.update(sample, output);
    assert(!failed.accepted());
    assert(failed.lanes[0] == LaneHealth::WrongFrame);
    assert(failed.lanes[1] == LaneHealth::StaleReadback);
    assert(failed.lanes[2] == LaneHealth::StaleAirData);
    sample = frame(11, 60000);
    sample.lanes[0].qualified = false;
    sample.lanes[1].navigation.time_us = 54999;
    failed = controller.update(sample, output);
    assert(failed.lanes[0] == LaneHealth::Unqualified);
    assert(failed.lanes[1] == LaneHealth::StaleNavigation);
    assert(controller.update(frame(11, 60000), output).accepted());
}

void clocks()
{
    FlightController controller;
    FlightOutput output{};
    constexpr Microseconds epoch = UINT32_MAX - 2499u;
    assert(controller.start(aircraft, plan(), hover(), UINT32_MAX, epoch) == StartStatus::Ready);
    assert(controller.update(frame(UINT32_MAX, epoch + 1000u), output).accepted());
    assert(controller.expected_frame() == 0);
    // Both the sample counter and the microsecond timer have wrapped.
    assert(controller.update(frame(0, epoch + period + 1001u), output).status ==
           FrameStatus::OutsideReleaseWindow);
    assert(controller.update(frame(0, epoch + period - 1000u), output).accepted());
    assert(controller.update(frame(1, epoch + 2 * period - 1001u), output).status ==
           FrameStatus::OutsideReleaseWindow);
    auto last = frame(1, epoch + 2 * period);
    last.request_return = true;
    assert(controller.update(last, output).accepted() && output.returning);
}
} // namespace

int main()
{
    activation();
    qualification();
    clocks();
}
