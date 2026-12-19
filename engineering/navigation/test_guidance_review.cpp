// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed observations. The route owner and publication reviewer use
// separate copies, so mutations cannot silently change the reference.
#include "GuidanceReview.hpp"
#include "FinalApproach.hpp"
#include "TangentBrake.hpp"
#include "YawReference.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>

#ifdef NDEBUG
#error "Guidance review requires active assertions"
#endif

namespace
{
using namespace opentriplex;

struct Review {
    OtPlan plan{};
    OtCursor cursor{};
    LaneSample sample{.qualified = true};
    FlightOutput command{};

    explicit Review(bool distance)
    {
        OtRoute route{.fix = {{0., 0., 20., 0.}, {3000., 0., 20., 0.}},
                      .count = 2,
                      .entry = OT_FROM_CRUISE,
                      .speed = 40.};
        if (distance)
            route.approach = example_approach;
        assert(ot_plan(&route, &plan) == OT_PLAN_OK);
    }

    void observe(double north, double speed, bool abort = false)
    {
        const OtPosition position{.frame = sample.frame + 1u,
                                  .north = north,
                                  .vn = speed,
                                  .altitude = 20.,
                                  .brake = unsigned(abort)};
        OtSetpoint target{};
        assert(ot_follow(&plan, &cursor, &position, &target));
        sample.frame = position.frame;
        sample.navigation.position_m = {north, 0., -20.};
        sample.navigation.velocity_mps = {speed, 0., 0.};
        command = {.frame = sample.frame,
                   .leg = target.leg,
                   .route_phase = target.phase,
                   .diverted = bool(target.diverted),
                   .target_ground_speed_mps = target.speed,
                   .approach = target.approach,
                   .tangent = target.tangent,
                   .target_acceleration_mps2 = target.acceleration};
        assert(accepted());
    }

    bool accepted() const { return review_stop(plan, cursor, sample, command); }
};

void monitoring_and_braking()
{
    Review r{true};
    r.observe(0., 40.);
    assert(r.command.approach.flags == OT_APPROACH_MONITORING);
    auto broken = r;
    broken.command.approach = {};
    assert(!broken.accepted());
    broken = r;
    broken.sample.navigation.position_m.north += .01;
    assert(!broken.accepted());

    r.observe(2260., 40.);
    r.observe(2260.2, 40.);
    assert(r.command.route_phase == OT_BRAKE && r.command.approach.braking_mps2 > 0.);
    broken = r;
    auto& report = broken.command.approach;
    // The report still passes its standalone scalar and margin checks.
    // The measured speed, braking credit and plan do not support it.
    report.stopping_m -= .01;
    report.margin_m = report.remaining_m - report.stopping_m;
    assert(valid_approach_report(report));
    assert(!broken.accepted());
    broken = r;
    broken.command.approach = {};
    assert(!broken.accepted());
    broken = r;
    broken.command.target_acceleration_mps2 *= -1.;
    assert(!broken.accepted());
    broken = r;
    broken.command.approach.flags |= OT_APPROACH_PAUSED | OT_APPROACH_PEER_PAUSE;
    assert(!broken.accepted());
    broken = r;
    ++broken.cursor.frame;
    assert(!broken.accepted());
    broken = r;
    ++broken.sample.frame;
    assert(!broken.accepted());
    broken = r;
    broken.command.selected_lane = lane_count;
    assert(!broken.accepted());

    r.cursor.approach.speed_mps = r.cursor.approach.braking_mps2 = 0.;
    r.observe(3000., 0.);
    assert(r.command.route_phase == OT_HOLD);
}

void tangent_and_hold()
{
    for (bool divert : {false, true}) {
        Review r{divert};
        r.observe(0., 40.);
        r.observe(divert ? 20. : 2300., 40., divert);
        assert(r.command.route_phase == OT_BRAKE && r.command.diverted == divert);
        assert(r.command.tangent.flags & OT_TANGENT_ACTIVE);
        auto broken = r;
        broken.command.diverted = !divert;
        assert(!broken.accepted());
        broken = r;
        broken.cursor.anchor_n += .01;
        assert(!broken.accepted());
        broken = r;
        broken.command.tangent.remaining_m += .01;
        broken.command.tangent.margin_m =
            broken.command.tangent.remaining_m - broken.command.tangent.stopping_m;
        assert(valid_tangent_report(broken.command.tangent));
        assert(!broken.accepted());
        broken = r;
        broken.sample.navigation.velocity_mps.north -= .01;
        assert(!broken.accepted());
        broken = r;
        broken.command.tangent = {};
        assert(!broken.accepted());

        OtBrake stop{};
        assert(ot_brake(r.cursor.entry_speed, 0., 0., &stop));
        r.cursor.tangent.speed_mps = r.cursor.tangent.acceleration_mps2 = 0.;
        r.observe(r.cursor.anchor_n + stop.stop_distance, 0.);
        assert(r.command.route_phase == OT_HOLD);
        r.command.target_acceleration_mps2 += .01;
        assert(!r.accepted());
    }

    Review held{false};
    held.plan.entry = OT_FROM_HOVER;
    held.command.frame = held.sample.frame = 12u;
    assert(held.accepted());
    held.command.route_phase = held.cursor.phase = OT_ENROUTE;
    assert(!held.accepted());
}

void yaw_wrap_and_history()
{
    constexpr double pi = std::numbers::pi;
    FlightOutput cmd{.frame = 0u, .yaw_rad = -pi + .0002, .heading_weight = .75};
    F11YawHistory now{1u, cmd.frame, cmd.yaw_rad, cmd.heading_weight};
    F11YawHistory previous{1u, UINT32_MAX, pi - .0002, .7};
    assert(review_yaw({}, now, cmd));
    assert(review_yaw(previous, now, cmd));
    previous.frame = UINT32_MAX - 1u;
    assert(!review_yaw(previous, now, cmd));
    previous.frame = UINT32_MAX;
    cmd.wing.yaw_rate_rad_s = std::nextafter(maximum_yaw_rate_rad_s, 1.);
    assert(!review_yaw(previous, now, cmd));
    cmd.wing.yaw_rate_rad_s = maximum_yaw_rate_rad_s;
    now.yaw_rad = cmd.yaw_rad = -pi + .001;
    assert(!review_yaw(previous, now, cmd));
    now.yaw_rad = cmd.yaw_rad = pi + .0001;
    assert(!review_yaw({}, now, cmd));
    now.yaw_rad = cmd.yaw_rad = std::numeric_limits<double>::infinity();
    assert(!review_yaw({}, now, cmd));
}
} // namespace

int main()
{
    monitoring_and_braking();
    tangent_and_hold();
    yaw_wrap_and_history();
}
