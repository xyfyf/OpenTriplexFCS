// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightComputer.hpp"
#include <cassert>
#include <cmath>

namespace fixtures
{
using namespace opentriplex;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr NavOrigin datum{.cos_lat = 1.f, .p0 = 101325.f, .field = {22.f, 0.f, 41.f}};
constexpr Microseconds step = 5000;

inline Alignment alignment(Microseconds epoch = 0)
{
    Alignment a{};
    a.reference = datum;
    a.initial.time_us = epoch;
    a.initial.position_m.down = -12.;
    return a;
}

inline FlightPlan plan()
{
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.};
    route.waypoints[0].height_m = 12.;
    route.waypoints[1] = {.north_m = 4200., .height_m = 12.};
    return route;
}

inline Actuators hover()
{
    Actuators previous{};
    previous.thrust_newtons.fill(aircraft.mass_kg * 9.80665 / 6.);
    return previous;
}

inline LaneObservations readings(Microseconds now, unsigned tow, bool aids = true)
{
    LaneObservations lane{};
    auto& z = lane.sensors;
    z.imu = ImuData{.a = {0.f, 0.f, -9.80665f}, .temp_c = 22.f, .us = now};
    if (aids) {
        z.barometer = Pressure{.pa = static_cast<float>(datum.p0 * (1. - 12. / 8434.5)), .us = now};
        z.magnetic = Magnetic{.ut = {22.f, 0.f, 41.f}, .us = now};
        z.gnss = NavPvt{.tow_ms = tow,
                        .local_us = now,
                        .hacc_mm = 400,
                        .vacc_mm = 700,
                        .msl_mm = 12000,
                        .sv = 10,
                        .fix = 3};
        z.pitot = PitotReading{Pressure{.pa = 0.f, .us = now}, 1.225};
    }
    lane.feedback = {.qualified = true, .time_us = now, .measured = hover()};
#if OT_NAV_DIM == 22
    lane.feedback.external_wind_mps = NorthEastDown{};
#endif
    return lane;
}

inline MeasurementFrame frame(FrameNumber number, Microseconds now)
{
    MeasurementFrame sample{.number = number, .release_us = now};
    for (auto& lane : sample.lanes)
        lane = readings(now, now / 1000);
    return sample;
}
} // namespace fixtures
