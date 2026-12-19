// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed, equal values demonstrate calls only. They do not model three
// independent sensor installations or represent a qualified aircraft.
#pragma once
#include <FlightComputer.hpp>
#include <Departure.hpp>
#include <CorridorProtection.hpp>

namespace example
{
using namespace opentriplex;

constexpr double height_m = 12.;
constexpr float reference_pa = 101325.f;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr Microseconds tick_us = FlightController::period_us;

inline LaneObservations at_rest(const Actuators& measured)
{
    LaneObservations lane{};
    auto& readings = lane.sensors;
    readings.imu = ImuData{.a = {0.f, 0.f, -9.80665f}, .temp_c = 25.f, .us = tick_us};
    readings.magnetic = Magnetic{.ut = {22.f, 0.f, 41.f}, .us = tick_us};
    readings.barometer =
        Pressure{.pa = static_cast<float>(reference_pa * (1. - height_m / 8434.5)), .us = tick_us};
    readings.gnss = NavPvt{.tow_ms = 5,
                           .local_us = tick_us,
                           .hacc_mm = 400,
                           .vacc_mm = 700,
                           .msl_mm = 12000,
                           .sv = 10,
                           .fix = 3};
    readings.pitot = PitotReading{Pressure{.pa = 0.f, .us = tick_us}, 1.225};
    lane.feedback = {.qualified = true, .time_us = tick_us, .measured = measured};
    lane.feedback.external_wind_mps = NorthEastDown{};
    return lane;
}

inline Alignments initial_alignment()
{
    Alignments initial{};
    for (auto& alignment : initial) {
        alignment.reference = {.cos_lat = 1.f, .p0 = reference_pa, .field = {22.f, 0.f, 41.f}};
        alignment.initial.position_m.down = -height_m;
    }
    return initial;
}

inline FlightPlan local_route()
{
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.};
    route.launch = example_launch;
    route.corridor = example_corridor;
    route.waypoints[0].height_m = height_m;
    route.waypoints[1] = {.north_m = 4200., .height_m = height_m};
    return route;
}

inline Actuators hover()
{
    Actuators previously_issued{};
    previously_issued.thrust_newtons.fill(aircraft.mass_kg * 9.80665 / 6.);
    return previously_issued;
}

inline MeasurementFrame observation()
{
    MeasurementFrame frame{.number = 0, .release_us = tick_us};
    for (auto& lane : frame.lanes)
        lane = at_rest(hover());
    return frame;
}
} // namespace example
