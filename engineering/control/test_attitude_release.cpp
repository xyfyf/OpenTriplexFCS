// SPDX-License-Identifier: GPL-3.0-or-later
// 三路姿态交接 / Fixed measurements only. The reviewer stays one publication behind.
#include "AttitudeCommand.hpp"
#include "FlightController.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr OtAttitudeLimits limits{.roll_accel_rad_s2 = 1.2, .pitch_accel_rad_s2 = 1.};
constexpr double dt = FlightController::period_us * 1.e-6;
constexpr double tolerance = 1.e-12;
constexpr double cruise = 60.;
constexpr double initial_pitch = .13;

FlightPlan route(OtAttitudeLimits config)
{
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = cruise, .entry = Entry::Cruise};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    plan.attitude_limits = config;
    return plan;
}

// Check the actual release against the two successive samples, independently
// of the internal braking-distance calculation.
void check_axis(OtAttitudeProfile before, OtAttitudeProfile after, double target, double feed,
                double peak, double acceleration, bool recovery)
{
    const double travel = after.angle_rad - before.angle_rad;
    assert(std::abs(after.angle_rad) <= .24 && std::abs(after.rate_rad_s) <= peak);
    assert(std::abs(travel) <= peak * dt + tolerance);
    if (recovery) {
        assert(feed == 0.);
        assert(after.angle_rad >= std::min(before.angle_rad, target));
        assert(after.angle_rad <= std::max(before.angle_rad, target));
        assert(std::abs(std::abs(travel) -
                        std::min(std::abs(target - before.angle_rad), peak * dt)) <= tolerance);
    } else {
        assert(feed == after.rate_rad_s);
        assert(std::abs(after.rate_rad_s - before.rate_rad_s) <= acceleration * dt + tolerance);
        assert(std::abs(travel - .5 * dt * (before.rate_rad_s + after.rate_rad_s)) <= tolerance);
    }
}

struct Release {
    FlightController producer{}, reviewer{};
    Actuators previous{};
    SensorFrame frame{};
    FlightOutput out{};
    OtAttitudeHistory last{};

    explicit Release(OtAttitudeLimits config = limits)
    {
        // Both clocks wrap on the second publication.
        frame.number = std::numeric_limits<FrameNumber>::max();
        frame.release_us = std::numeric_limits<Microseconds>::max() - 1000u;
        previous.thrust_newtons.fill(740.);
        previous.tilt_radians.fill(F11_HALF_PI);
        previous.surface_radians = {0., 0., .11, .11};
        for (auto *controller : {&producer, &reviewer})
            assert(controller->start(aircraft, route(config), previous, frame.number,
                                     frame.release_us) == StartStatus::Ready);
        for (auto& lane : frame.lanes) {
            lane.qualified = true;
            lane.navigation.position_m.down = -12.;
            lane.navigation.velocity_mps.north = cruise;
            lane.air.density_kg_m3 = 1.225;
            lane.air.wing_support_fraction = .98;
            lane.measured = previous;
        }
        observe(initial_pitch);
    }

    // Tiny, distinct starting angles make a private lane history distinguishable
    // from the previous winner on both axes, even after a single publication.
    void observe(double pitch)
    {
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& lane = frame.lanes[i];
            const double bank = .032 + .00002 * i;
            const double nose = pitch + .00002 * i;
            const double cr = std::cos(.5 * bank), sr = std::sin(.5 * bank);
            const double cp = std::cos(.5 * nose), sp = std::sin(.5 * nose);
            lane.navigation.attitude = {cp * cr, cp * sr, sp * cr, -sp * sr};
            lane.air.axial_speed_mps = cruise * std::cos(nose);
            lane.frame = frame.number;
            lane.air.time_us = lane.navigation.time_us = lane.readback_time_us = frame.release_us;
        }
    }

    void produce(unsigned votes)
    {
        assert(producer.update(frame, out).accepted());
        assert(out.frame == frame.number && out.selected_lane < lane_count);
        assert(out.voting_mask == votes && (votes & (1u << out.selected_lane)));
        assert(out.command.follows(previous, out.mode));
        assert(reviewer.confirms_attitude(frame, out));
        const auto& p = out.attitude_profile;
        assert((p.flags & OT_PROFILE_ACTIVE) && p.issued.active == 1u);
        assert(p.issued.frame == frame.number);
        assert(out.roll_rad == p.issued.roll.angle_rad &&
               out.pitch_rad == p.issued.pitch.angle_rad);
        if (last.active) {
            assert(!(p.flags & OT_PROFILE_RESET));
            assert(same_attitude_history(p.origin, last));
        } else {
            assert(p.flags & OT_PROFILE_RESET);
            assert(!p.origin.active && !p.origin.frame);
            assert(p.origin.roll.rate_rad_s == 0. && p.origin.pitch.rate_rad_s == 0.);
            const double offset = .00002 * out.selected_lane;
            assert(std::abs(p.origin.roll.angle_rad - (.032 + offset)) < tolerance);
            assert(std::abs(p.origin.pitch.angle_rad - (initial_pitch + offset)) < tolerance);
        }
        check_axis(p.origin.roll, p.issued.roll, p.roll_target_rad, p.roll_feed_rad_s, .30,
                   limits.roll_accel_rad_s2, p.flags & OT_PROFILE_ROLL_RECOVERY);
        check_axis(p.origin.pitch, p.issued.pitch, p.pitch_target_rad, p.pitch_feed_rad_s, .32,
                   limits.pitch_accel_rad_s2, p.flags & OT_PROFILE_PITCH_RECOVERY);
    }

    void reject_output(auto edit) const
    {
        auto changed = out;
        edit(changed);
        assert(!reviewer.confirms_attitude(frame, changed));
    }

    void reject_input(SensorFrame changed, FrameStatus status)
    {
        std::array<unsigned char, sizeof(FlightOutput)> before{};
        std::memcpy(before.data(), &out, sizeof(out));
        assert(producer.update(changed, out).status == status);
        assert(std::memcmp(before.data(), &out, sizeof(out)) == 0);
        assert(producer.expected_frame() == frame.number);
    }

    void commit()
    {
        FlightOutput checked{};
        assert(reviewer.update(frame, checked).accepted());
        assert(checked.selected_lane == out.selected_lane &&
               checked.voting_mask == out.voting_mask);
        assert(same_attitude_report(checked.attitude_profile, out.attitude_profile));
        assert(!reviewer.confirms_attitude(frame, out));
        last = out.attitude_profile.issued;
        previous = out.command;
        ++frame.number;
        frame.release_us += FlightController::period_us;
    }
};

void handover_and_retry()
{
    Release t;
    t.produce(7u);
    const auto& first = t.out.attitude_profile;
    assert(first.flags == (OT_PROFILE_ACTIVE | OT_PROFILE_RESET));
    assert(first.roll_feed_rad_s != 0. && first.pitch_feed_rad_s != 0.);
    const unsigned winner = t.out.selected_lane;
    t.reject_output([](auto& x) { x.attitude_profile.origin.roll.angle_rad += .00001; });
    t.reject_output([](auto& x) { x.attitude_profile.flags ^= OT_PROFILE_RESET; });
    auto swapped = t.frame;
    swapped.lanes[winner] = t.frame.lanes[(winner + 1u) % lane_count];
    assert(!t.reviewer.confirms_attitude(swapped, t.out));
    t.commit();

    // Losing the winner must not consume a second acceleration step, even
    // after two failed attempts to publish this frame.
    assert(t.frame.number == 0u);
    t.frame.lanes[winner].qualified = false;
    t.observe(initial_pitch);
    auto changed = t.frame;
    --changed.number;
    t.reject_input(changed, FrameStatus::OutOfSequence);
    changed = t.frame;
    changed.lanes[(winner + 1u) % lane_count].qualified = false;
    t.reject_input(changed, FrameStatus::InsufficientSensors);
    const unsigned pair = 7u ^ (1u << winner);
    t.produce(pair);
    assert(t.out.selected_lane != winner);
    assert(t.out.attitude_profile.flags == OT_PROFILE_ACTIVE);
    t.reject_output([](auto& x) { x.attitude_profile = {}; });
    t.reject_output([](auto& x) { ++x.attitude_profile.origin.frame; });
    t.reject_output([](auto& x) { x.attitude_profile.origin.pitch.rate_rad_s = 0.; });
    t.reject_output([](auto& x) { x.attitude_profile.issued.roll.rate_rad_s += .001; });
    t.reject_output([](auto& x) { ++x.attitude_profile.issued.frame; });
    t.reject_output([](auto& x) { x.attitude_profile.pitch_feed_rad_s += .001; });
    t.reject_output([](auto& x) { x.attitude_profile.roll_target_rate_rad_s += .001; });
    // An altered trim can yield exactly the same saturated first step.
    // The reviewer must also reconstruct the two targets.
    t.reject_output([](auto& x) { x.attitude_profile.roll_target_rad -= .00001; });
    t.reject_output([](auto& x) { x.attitude_profile.pitch_target_rad -= .00001; });
    t.reject_output([](auto& x) { x.pitch_rad += .00001; });
    t.reject_output([](auto& x) {
        x.roll_rad += .00001;
        x.attitude_profile.issued.roll.angle_rad = x.roll_rad;
    });
    changed = t.frame;
    changed.lanes[t.out.selected_lane].qualified = false;
    assert(!t.reviewer.confirms_attitude(changed, t.out));
    t.commit();

    // High incidence cancels both trends. Recovery can override acceleration
    // but its angular travel is bounded and no rate impulse may be fed forward.
    t.observe(.23);
    t.produce(pair);
    assert(t.out.protection_flags & OT_FLOW_LIMIT);
    const auto& recovery = t.out.attitude_profile;
    assert(recovery.flags ==
           (OT_PROFILE_ACTIVE | OT_PROFILE_ROLL_RECOVERY | OT_PROFILE_PITCH_RECOVERY));
    assert(recovery.roll_target_rate_rad_s == 0.);
    assert(recovery.issued.roll.rate_rad_s != 0.);
    t.reject_output([](auto& x) { x.attitude_profile.flags ^= OT_PROFILE_PITCH_RECOVERY; });
    t.reject_output([](auto& x) {
        x.attitude_profile.roll_feed_rad_s = x.attitude_profile.issued.roll.rate_rad_s;
    });
    t.commit();
}

void configuration()
{
    Release disabled(OtAttitudeLimits{});
    assert(disabled.producer.update(disabled.frame, disabled.out).accepted());
    assert(same_attitude_report(disabled.out.attitude_profile, {}));
    assert(disabled.reviewer.confirms_attitude(disabled.frame, disabled.out));
    disabled.reject_output([](auto& x) { x.attitude_profile.flags = OT_PROFILE_ACTIVE; });
    disabled.reject_output([](auto& x) { x.attitude_profile.pitch_feed_rad_s = .01; });

    const auto start = [&](OtAttitudeLimits config, StartStatus expected) {
        FlightController controller{};
        assert(controller.start(aircraft, route(config), disabled.previous, 0, 0) == expected);
        assert(controller.active() == (expected == StartStatus::Ready));
    };
    start({.10, 10.}, StartStatus::Ready);
    start({10., .10}, StartStatus::Ready);
    for (double value :
         {0., -.1, std::nextafter(.1, 0.), std::nextafter(10., 11.),
          std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        start({value, 1.}, StartStatus::InvalidRoute);
        start({1., value}, StartStatus::InvalidRoute);
    }
}
} // namespace

int main()
{
    configuration();
    handover_and_retry();
}
