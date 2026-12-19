// SPDX-License-Identifier: GPL-3.0-or-later
// One observation. Compare independent and simultaneous steering margins.
#include <FlightController.hpp>
#include <cstdio>

namespace
{
using namespace opentriplex;

bool observe(OtMomentFloor floor, bool expected_hold)
{
    constexpr Aircraft aircraft{.mass_kg = 2400.};
    FlightPlan plan{.count = 2,
                    .cruise_ground_speed_mps = 60.,
                    .min_projected_support = .95,
                    .moment_floor = floor};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    Actuators previous{};
    previous.thrust_newtons.fill(aircraft.mass_kg * F11_G / 6.);
    SensorFrame input{};
    for (auto& lane : input.lanes) {
        lane.qualified = true;
        lane.navigation.position_m.down = -12.;
        lane.navigation.angular_rate_rad_s = {.0004, .0003, .0002};
        lane.air.density_kg_m3 = 1.225;
        lane.measured = previous;
    }
    FlightController controller;
    FlightOutput out{};
    if (controller.start(aircraft, plan, previous, 0u, 0u) != StartStatus::Ready ||
        !controller.update(input, out).accepted() || !controller.confirms_feedback(input, out))
        return false;
    const auto& feedback = out.feedback.lane[out.selected_lane];
    const auto& m = feedback.moments;
    std::printf("roll/pitch/yaw %4.0f/%3.0f/%2.0f Nm, axis masks 0x%x/0x%x, ", floor.roll_nm,
                floor.pitch_nm, floor.yaw_nm, m.negative_mask, m.positive_mask);
    if (m.box.active)
        std::printf("joint scale %.5f, short corners 0x%02x, growth %.3f, ", m.box.minimum_scale,
                    m.box.short_corners, feedback.rate_budget.growth_fraction);
    else
        std::printf("separate axes, ");
    std::printf("hold %u, PID mask 0x%x\n", unsigned(out.moment_hold), feedback.blocked_rate_axes);
    return out.voting_mask == 7u && m.status == F11_MOMENT_SOLVED && !m.negative_mask &&
           !m.positive_mask && m.box.active == floor.coupled &&
           bool(m.box.short_corners) == expected_hold && out.moment_hold == expected_hold &&
           feedback.blocked_rate_axes == (expected_hold ? 7u : 0u);
}
} // namespace

int main()
{
    return observe({1800., 650., 50., 0u}, false) && observe({1800., 650., 50., 1u}, true) &&
                   observe({900., 325., 25., 1u}, false)
               ? 0
               : 1;
}
