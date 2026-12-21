// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex::codec
{
inline F11Actuators pack(const Actuators& source) noexcept
{
    F11Actuators result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        result.thrust[i] = source.thrust_newtons[i];
        result.tilt[i] = source.tilt_radians[i];
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        result.surface[i] = source.surface_radians[i];
    return result;
}

inline Actuators unpack(const F11Actuators& source) noexcept
{
    Actuators result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        result.thrust_newtons[i] = source.thrust[i];
        result.tilt_radians[i] = source.tilt[i];
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        result.surface_radians[i] = source.surface[i];
    return result;
}

inline F11Sense estimate(const LaneSample& lane, const Aircraft& aircraft,
                         Microseconds release_us) noexcept
{
    const auto& nav = lane.navigation;
    const auto& q = nav.attitude;
    const auto& rate = nav.angular_rate_rad_s;
    const auto& wind = lane.air.wind_mps;
    const auto& cg = aircraft.center_of_gravity_m;
    return {
        .nav =
            {
                .p = {nav.position_m.north, nav.position_m.east, nav.position_m.down},
                .v = {nav.velocity_mps.north, nav.velocity_mps.east, nav.velocity_mps.down},
                .q = {q.w, q.x, q.y, q.z},
                .omega = {rate.forward, rate.right, rate.down},
            },
        .feedback = pack(lane.measured),
        .speed = lane.air.axial_speed_mps,
        .wind = {wind.north, wind.east, wind.down},
        .density = lane.air.density_kg_m3,
        .mass = aircraft.mass_kg,
        .cg = {cg.forward, cg.right, cg.down},
        .wing_fraction = lane.air.wing_support_fraction,
        .winding = .5,
        .wind_stamp = lane.air.wind_time_us ? OtWindStamp{1u, *lane.air.wind_time_us, release_us}
                                            : OtWindStamp{},
    };
}
} // namespace opentriplex::codec
