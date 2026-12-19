// SPDX-License-Identifier: GPL-3.0-or-later
// Same hover observation, two research thresholds. No plant or actuator I/O.
#include <FlightController.hpp>
#include <cmath>
#include <cstdio>

namespace
{
using namespace opentriplex;

bool observe(double yaw_floor_nm, bool expect_hold)
{
    constexpr Aircraft aircraft{.mass_kg = 2400.};
    FlightPlan plan{.count = 2,
                    .cruise_ground_speed_mps = 60.,
                    .min_projected_support = .95,
                    .moment_floor = {100., 100., yaw_floor_nm}};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    Actuators initial{};
    initial.thrust_newtons.fill(aircraft.mass_kg * F11_G / 6.);
    SensorFrame frame{};
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.navigation.position_m.down = -12.;
        lane.navigation.angular_rate_rad_s.down = .001;
        lane.air.density_kg_m3 = 1.225;
        lane.measured = initial;
    }
    FlightController controller;
    FlightOutput output{};
    if (controller.start(aircraft, plan, initial, 0u, 0u) != StartStatus::Ready ||
        !controller.update(frame, output).accepted() ||
        !controller.confirms_feedback(frame, output))
        return false;

    const auto& lane = output.feedback.lane[output.selected_lane];
    const auto& m = lane.moments;
    std::printf("yaw floor %4.1f Nm, available -%5.2f / +%5.2f Nm, residual %+.5f Nm, "
                "hold %u, blocked rate axes 0x%x\n",
                yaw_floor_nm, m.negative_nm[2], m.positive_nm[2], lane.residual[3],
                unsigned(output.moment_hold), lane.blocked_rate_axes);
    const unsigned expected = expect_hold ? 4u : 0u;
    return output.voting_mask == 7u && output.moment_hold == expect_hold &&
           m.status == F11_MOMENT_SOLVED && !m.positive_mask && m.negative_mask == expected &&
           !lane.limited && std::abs(lane.residual[3]) < .01 && lane.blocked_rate_axes == expected;
}
} // namespace

int main()
{
    return observe(40., false) && observe(60., true) ? 0 : 1;
}
