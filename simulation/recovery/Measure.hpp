// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightCodec.hpp"
#include "tilt11.h"
#include <cmath>

namespace opentriplex
{
inline SensorFrame measure(const F11Plant& plant, const F11World& world, const F11Loads& loads,
                    unsigned tick, double hottest)
{
    const auto& b = plant.body;
    SensorFrame frame{.number = tick, .release_us = tick * 5000u};
    for (auto& s : frame.lanes) {
        s.qualified = true;
        s.frame = tick;
        auto& n = s.navigation;
        n.time_us = s.air.time_us = s.readback_time_us = frame.release_us;
        n.position_m = {b.p[0], b.p[1], b.p[2]};
        n.velocity_mps = {b.v[0], b.v[1], b.v[2]};
        n.attitude = {b.q[0], b.q[1], b.q[2], b.q[3]};
        n.angular_rate_rad_s = {b.omega[0], b.omega[1], b.omega[2]};
        n.specific_force_mps2 = BodyAxes{loads.force[0] / world.mass, loads.force[1] / world.mass,
                                         loads.force[2] / world.mass};
        s.air.axial_speed_mps = std::sqrt(2. * loads.pressure / world.rho);
        s.air.density_kg_m3 = world.rho;
        // Match the mission monitor's local vertical aerodynamic support.
        // Scalar wing lift alone ignores bank, drag and body forces.
        const auto& q = b.q;
        const double down = 2. * (q[1] * q[3] - q[0] * q[2]) * loads.aero[0] +
                            2. * (q[2] * q[3] + q[0] * q[1]) * loads.aero[1] +
                            (1. - 2. * (q[1] * q[1] + q[2] * q[2])) * loads.aero[2];
        s.air.wing_support_fraction = -down / (world.mass * F11_G);
        s.air.wind_mps = {world.wind[0], world.wind[1], world.wind[2]};
        s.air.wind_time_us = frame.release_us;
        s.hottest_winding_c = hottest;
        s.measured = codec::unpack(plant.actual);
    }
    return frame;
}
} // namespace opentriplex
