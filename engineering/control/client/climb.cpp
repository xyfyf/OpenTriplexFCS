// SPDX-License-Identifier: GPL-3.0-or-later
// Compare three propulsive limits at one wing-borne observation.
#include <ClimbPower.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    // True airspeed is 60 m/s, with the nose 0.13 rad above the horizon.
    AirPathSample sample{.attitude = {std::cos(.065), 0., std::sin(.065), 0.},
                         .velocity_mps = {60., 0., 0.},
                         .axial_mps = 60. * std::cos(.13),
                         .mass_kg = 2400.,
                         .wing_fraction = .99,
                         .support_fraction = .95};
    sample.tilt_rad.fill(F11_HALF_PI);
    sample.previous_n.fill(740.);
    unsigned reduced = 0;
    for (double cap_n : {940., 800., 730.}) {
        sample.limits = ThrustLimits::uniform(cap_n);
        const auto range = air_path_authority(sample);
        if (!range || range->path.status != OT_PATH_POWER_USABLE)
            return 1;
        const auto climb = limit_climb({.path = range->path,
                                        .mass_kg = sample.mass_kg,
                                        .density_kg_m3 = 1.225,
                                        .tas_rate_mps2 = .05,
                                        .requested_mps = 1.});
        if (!climb)
            return 2;
        std::printf("cap %.0f N/motor, excess %.1f kW, kinetic %.1f kW, "
                    "ground climb bound %+.3f m/s, request 1.000 -> %.3f m/s\n",
                    cap_n, climb->maximum_excess_w / 1000., climb->kinetic_w / 1000.,
                    climb->maximum_ground_climb_mps, climb->permitted_mps);
        if (climb->flags & OT_CLIMB_POWER_LIMITED)
            ++reduced;
        if (cap_n == 730. &&
            (!(climb->flags & OT_CLIMB_POWER_BELOW_LEVEL) || climb->permitted_mps != 0.))
            return 3;
    }
    return reduced == 2u ? 0 : 4;
}
