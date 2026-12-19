// SPDX-License-Identifier: GPL-3.0-or-later
// 三通道先投票，复核方仍保留上一帧历史。只输入固定观测，不积分飞机运动。
#include "FlightController.hpp"
#include "TurnSchedule.hpp"
#include <cassert>
#include <cmath>

namespace
{
using namespace opentriplex;
constexpr double cruise_mps = 60.;
constexpr double pitch_rad = .13;

struct Release {
    FlightController producer, reviewer;
    SensorFrame frame{};
    FlightOutput out{};

    Release()
    {
        FlightPlan route{.count = 3,
                         .cruise_ground_speed_mps = cruise_mps,
                         .entry = Entry::Cruise,
                         .wind_speed_margin_mps = 8.};
        route.waypoints[0] = {0., -4000., 12.};
        route.waypoints[1] = {6200., -4000., 12., 3600.};
        route.waypoints[2] = {6200., 4800., 12.};

        Actuators previous{};
        previous.tilt_radians.fill(F11_HALF_PI);
        previous.thrust_newtons.fill(740.);
        previous.surface_radians = {0., 0., .11, .11};
        for (auto *controller : {&producer, &reviewer})
            assert(controller->start({.mass_kg = 2400.}, route, previous, 0, 0) ==
                   StartStatus::Ready);
        for (auto& lane : frame.lanes) {
            lane.qualified = true;
            lane.navigation.position_m = {0., -4000., -12.};
            lane.navigation.velocity_mps.north = cruise_mps;
            lane.navigation.attitude = {std::cos(.5 * pitch_rad), 0., std::sin(.5 * pitch_rad), 0.};
            lane.air.axial_speed_mps = cruise_mps * std::cos(pitch_rad);
            lane.air.density_kg_m3 = 1.225;
            lane.air.wing_support_fraction = .98;
            lane.measured = previous;
        }
        // Use the normal authority dwell and blending. Neither controller
        // has access to the other's vote or internal state.
        for (unsigned i = 0; i < 400; ++i) {
            produce();
            assert(!out.turn.flags);
            commit();
            if (out.mode == OT_WING && out.energy_weight >= .90 && out.heading_weight >= .90 &&
                out.bank_weight >= .90 && !out.protection_flags)
                return;
        }
        assert(false && "cruise authority not established");
    }

    void produce(unsigned expected_votes = 7u)
    {
        for (auto& lane : frame.lanes) {
            lane.frame = frame.number;
            lane.air.time_us = lane.navigation.time_us = lane.readback_time_us = frame.release_us;
        }
        assert(reviewer.expected_frame() == frame.number);
        assert(producer.update(frame, out).accepted());
        assert(out.voting_mask == expected_votes && out.selected_lane < lane_count);
        assert(reviewer.confirms_turn(frame, out));
    }

    void commit()
    {
        FlightOutput checked{};
        assert(reviewer.update(frame, checked).accepted());
        assert(checked.selected_lane == out.selected_lane &&
               same_turn_report(checked.turn, out.turn));
        ++frame.number;
        frame.release_us += FlightController::period_us;
    }

    void approach(double north_m)
    {
        // Wind from the north-east. The most restrictive headwind occurs
        // halfway around the turn, not at the current bearing.
        const double half_yaw = .5 * std::atan2(14., cruise_mps + 14.);
        const double cy = std::cos(half_yaw), sy = std::sin(half_yaw);
        const double cp = std::cos(.5 * pitch_rad), sp = std::sin(.5 * pitch_rad);
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& lane = frame.lanes[i];
            // Small, vote-compatible offsets make the winning lane observable.
            lane.navigation.position_m.north = north_m + .10 * i;
            lane.navigation.attitude = {cy * cp, -sy * sp, cy * sp, sy * cp};
            lane.air.wind_mps = {-14., -14., 0.};
            lane.air.axial_speed_mps = std::hypot(cruise_mps + 14., 14.) * std::cos(pitch_rad);
        }
        produce();
        assert(out.mode == OT_WING && out.route_phase == OT_ENROUTE && out.leg == 0u);
        assert(out.turn.flags & OT_TURN_ACTIVE);
    }
};

void scheduled_release()
{
    Release test;
    test.approach(1950.);
    const auto& out = test.out;
    const auto& reviewer = test.reviewer;
    assert(!turn_blocked(out.turn) && (out.turn.flags & OT_TURN_ADJUSTING));
    assert(out.target_ground_speed_mps < cruise_mps && out.target_acceleration_mps2 < 0.);
    const auto reject_output = [&](auto edit) {
        auto changed = out;
        edit(changed);
        assert(!reviewer.confirms_turn(test.frame, changed));
    };
    reject_output([](auto& x) { x.turn = {}; });
    reject_output([](auto& x) { x.turn.required_m -= .1; });
    reject_output([](auto& x) { x.turn.goal_mps += .1; });
    reject_output([](auto& x) { x.turn.flags ^= OT_TURN_MEASURED; });
    reject_output([](auto& x) { x.target_ground_speed_mps += .1; });
    reject_output([](auto& x) {
        x.turn.speed_mps += .1;
        x.target_ground_speed_mps = x.turn.speed_mps;
    });
    reject_output([](auto& x) { x.target_acceleration_mps2 = 0.; });
    reject_output([](auto& x) { x.target_climb_mps = .1; });
    reject_output([](auto& x) { x.target_height_m += .1; });
    reject_output([](auto& x) { x.target_course_rad += .01; });
    reject_output([](auto& x) { x.target_climb_accel_mps2 = .1; });
    reject_output([](auto& x) { x.selected_axes = OT_SPEED_AXIS; });
    reject_output([](auto& x) { x.rejoining_axes = OT_LATERAL; });
    reject_output([](auto& x) { x.wind.status = OT_WIND_NOMINAL; });
    reject_output([](auto& x) { x.wind.goal_mps = 55.; });
    reject_output([](auto& x) { ++x.frame; });
    reject_output([](auto& x) { x.leg = OT_MAX_LEGS; });
    reject_output([](auto& x) { x.voting_mask &= ~(1u << x.selected_lane); });
    reject_output([](auto& x) { x.voting_mask = 1u << x.selected_lane; });
    reject_output([](auto& x) { x.voting_mask |= 1u << lane_count; });
    reject_output([](auto& x) { x.isolated_mask |= 1u << x.selected_lane; });
    reject_output([](auto& x) { x.isolated_mask |= 1u << lane_count; });
    reject_output([](auto& x) { x.selected_lane = (x.selected_lane + 1u) % lane_count; });
    reject_output([](auto& x) { x.selected_lane = lane_count; });

    const auto reject_sample = [&](auto edit) {
        auto changed = test.frame;
        edit(changed.lanes[out.selected_lane]);
        assert(!reviewer.confirms_turn(changed, out));
    };
    reject_sample([](auto& x) { x.air.wind_mps.east += .1; });
    reject_sample([](auto& x) { x.navigation.velocity_mps.north += .1; });
    reject_sample([](auto& x) { x.navigation.position_m.north += .1; });
    reject_sample([](auto& x) { x.qualified = false; });
    reject_sample([](auto& x) { ++x.frame; });
    reject_sample([](auto& x) { x.air.time_us -= FlightController::max_air_age_us + 1u; });
    reject_sample([](auto& x) { x.navigation.time_us -= FlightController::period_us; });
    reject_sample(
        [](auto& x) { x.readback_time_us -= FlightController::max_readback_age_us + 1u; });
    const auto original = test.frame;
    auto late = original;
    late.release_us += FlightController::allowed_release_error_us + 1u;
    assert(!reviewer.confirms_turn(late, out));
    assert(reviewer.confirms_turn(test.frame, out));
    test.commit();
    // Even a previously accepted report must not be replayed after commit.
    assert(!reviewer.confirms_turn(original, out));

    // A real lane change remains reviewable when its two peers carry the vote.
    const auto lost = out.selected_lane;
    test.frame.lanes[lost].qualified = false;
    test.produce(7u ^ (1u << lost));
    assert(out.selected_lane != lost && (out.turn.flags & OT_TURN_ACTIVE));
    test.commit();
}

void blocked_release()
{
    Release test;
    test.approach(2510.);
    assert(test.out.turn.flags & OT_TURN_ENTRY_SHORT);
    assert(test.out.protection_flags & OT_WIND_LIMIT);
    auto unprotected = test.out;
    unprotected.protection_flags &= ~unsigned(OT_WIND_LIMIT);
    assert(!test.reviewer.confirms_turn(test.frame, unprotected));
}
} // namespace

int main()
{
    scheduled_release();
    blocked_release();
}
