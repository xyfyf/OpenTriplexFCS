// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed observations, no aircraft dynamics. Start the counter at one so
// that the number on the screen also counts the observations supplied.
#include <FlightController.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    Actuators trim{};
    trim.thrust_newtons.fill(740.);
    trim.tilt_radians.fill(F11_HALF_PI);
    trim.surface_radians = {0., 0., .11, .11};
    FlightController controller;
    if (controller.start({.mass_kg = 2400.}, plan, trim, 1u, 0u) != StartStatus::Ready)
        return 1;

    SensorFrame frame{};
    FlightOutput out{};
    for (unsigned tick = 1; tick <= 402u; ++tick) {
        frame.number = tick;
        frame.release_us = (tick - 1u) * FlightController::period_us;
        // 第 60 帧只有 0 号更新。下一帧只有 1、2 号更新。
        const unsigned fresh = tick == 60u ? 1u : tick == 61u ? 6u : 7u;
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& lane = frame.lanes[i];
            lane.qualified = tick != 402u || i != out.selected_lane;
            lane.frame = tick;
            lane.navigation.time_us = lane.air.time_us = frame.release_us;
            if (fresh & (1u << i))
                lane.readback_time_us = frame.release_us;
            lane.navigation.position_m.down = -12.;
            lane.navigation.velocity_mps.north = 60.;
            lane.navigation.attitude = {std::cos(.065), 0., std::sin(.065), 0.};
            const double wind = tick <= 400u ? 0. : i == 0u ? .1 : -.1;
            lane.air.wind_mps.north = wind;
            lane.air.axial_speed_mps = (60. - wind) * std::cos(.13);
            lane.air.density_kg_m3 = 1.225;
            lane.air.wing_support_fraction = .98;
            lane.measured = trim;
        }
        // Two estimates require deceleration, one requires acceleration.
        // Remove the winning lane just before the second TAS command.
        if (tick > 400u)
            frame.selection = {.issued_frame = tick, .speed = SpeedMode::TrueAir, .speed_mps = 60.};
        const double energy = out.energy_weight;
        const double acceleration = out.target_acceleration_mps2;
        if (!controller.update(frame, out).accepted())
            return 2;
        if ((tick >= 59u && tick <= 61u) || tick > 400u)
            std::printf("%3u  votes=%u fresh=%u lane=%u %-8s energy=%.5f accel=%+.4f\n", tick,
                        out.voting_mask, out.fresh_readback_mask, out.selected_lane,
                        ot_wing_mode(out.mode), out.energy_weight, out.target_acceleration_mps2);
        if (tick == 60u && (out.mode != OT_TRANSFER || out.energy_weight != energy ||
                            out.fresh_readback_mask != 1u))
            return 3;
        if (tick == 61u && (out.mode != OT_WING || out.energy_weight <= energy ||
                            out.fresh_readback_mask != 6u))
            return 4;
        if (tick > 400u && (out.selected_axes != OT_SPEED_AXIS ||
                            std::abs(out.target_acceleration_mps2 - acceleration) > .003000001))
            return 5;
    }
    return 0;
}
