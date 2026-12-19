// SPDX-License-Identifier: GPL-3.0-or-later
// Read the same issued vector from three different estimates.
#include <FlightController.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    constexpr Aircraft aircraft{.mass_kg = 2400.};
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60., .min_projected_support = .95};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    Actuators initial{};
    initial.thrust_newtons.fill(aircraft.mass_kg * F11_G / 6.);
    FlightController controller;
    if (controller.start(aircraft, plan, initial, 0u, 0u) != StartStatus::Ready)
        return 1;

    // Six vertical axes. The aircraft is 5 cm low and drifting backwards.
    // Small gyro differences should leave a single compatible group.
    SensorFrame frame{};
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.navigation.position_m.down = -11.95;
        lane.navigation.velocity_mps.north = -.2;
        lane.air.density_kg_m3 = 1.225;
        lane.measured = initial;
    }
    frame.lanes[0].navigation.angular_rate_rad_s.forward = -.005;
    frame.lanes[2].navigation.angular_rate_rad_s.forward = .005;

    FlightOutput out{};
    if (!controller.update(frame, out).accepted() || !controller.confirms_feedback(frame, out))
        return 2;
    std::printf("selected %u, votes 0x%x, tracking 0x%x\n", out.selected_lane, out.voting_mask,
                out.feedback.tracking_mask);
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& row = out.feedback.lane[i];
        std::printf("lane %u  roll residual %+7.2f Nm  blocked rate axes 0x%x\n", i,
                    row.residual[1], row.blocked_rate_axes);
    }
    const auto& active = out.feedback.lane[out.selected_lane];
    const auto& force = active.force;
    std::printf("total residual %.3f N, along %.2f N, up %.3f N, blocked integrals 0x%x\n",
                active.residual[0], force.along.residual_n, force.up.residual_n, force.blocked);
    if (out.selected_lane != 1u || out.voting_mask != 7u ||
        !(out.feedback.lane[0].blocked_rate_axes & 1u) ||
        !(out.feedback.lane[2].blocked_rate_axes & 1u))
        return 3;
    return std::abs(active.residual[0]) < .01 && force.along.residual_n > 300. &&
                   force.blocked == OT_BLOCK_SPEED
               ? 0
               : 4;
}
