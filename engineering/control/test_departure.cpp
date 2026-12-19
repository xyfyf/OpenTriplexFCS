// SPDX-License-Identifier: GPL-3.0-or-later
// Measured departure, independent of any aircraft or actuator model.
#include "Departure.hpp"
#include "FinalApproach.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{
using namespace opentriplex;

OtLaunchEvidence healthy(uint32_t frame)
{
    return {.frame = frame, .valid = 1u, .can_support = 1u, .combined_fraction = 1.};
}

struct Frame {
    LaunchPoint point{.frame = UINT32_MAX,
                      .plan_speed_mps = 60.,
                      .straight_remaining_m = 4500.,
                      .reserve_m = 1330.};
    OtLaunchEvidence evidence = healthy(point.frame);
    OtLaunchState state{};
    OtLaunchReport report{};

    void accept()
    {
        assert(update_departure(example_launch, point, evidence, state, report));
        assert(valid_launch_report(report));
        assert(report.reference_mps == state.speed_mps);
        if (report.flags & OT_LAUNCH_CAPTURE) {
            assert(report.flags & OT_LAUNCH_PAUSE);
            assert(state.speed_mps == 0. && state.acceleration_mps2 == 0.);
        } else
            assert(report.acceleration_mps2 == state.acceleration_mps2);
        assert(std::abs(report.jerk_mps3) <= .6 + 1.e-10);
    }

    void advance(unsigned elapsed = 1u)
    {
        point.frame += elapsed;
        point.total_frames += elapsed;
        point.elapsed_frames = elapsed;
        evidence.frame = point.frame;
        accept();
    }

    void reject()
    {
        const auto before = state;
        const auto saved = report;
        assert(!update_departure(example_launch, point, evidence, state, report));
        assert(state.frame == before.frame && state.total_frames == before.total_frames &&
               state.speed_mps == before.speed_mps &&
               state.stable_samples == before.stable_samples);
        assert(report.flags == saved.flags && report.reference_mps == saved.reference_mps &&
               report.stable_samples == saved.stable_samples);
    }

    void ready()
    {
        accept();
        state.speed_mps = state.progress_speed_mps = point.along_mps = 60.;
        evidence.axial_mps = 60.;
        evidence.wing_established = 1;
    }
};

void timing_and_acceleration()
{
    Frame f;
    f.accept();
    assert(f.report.flags == OT_LAUNCH_ACTIVE && f.state.speed_mps == 0.);
    f.advance();
    assert(f.state.frame == 0u);
    assert(std::abs(f.state.speed_mps - .0000075) < 1.e-13);
    assert(std::abs(f.state.acceleration_mps2 - .003) < 1.e-13);
    f.reject(); // duplicate, including wrap around zero
    f.point.total_frames += 1;
    f.reject(); // a changed elapsed count cannot make a repeated frame fresh
    f.point.total_frames -= 1;
    f.advance(2);
    assert((f.report.flags & OT_LAUNCH_PAUSE) && (f.report.flags & OT_LAUNCH_GAP));
    assert(f.state.speed_mps == .5 * .003 * F11_DT && !f.state.stable_samples);
    f.advance();
    assert(f.report.acceleration_mps2 == 0.);
    f.evidence.valid = 0;
    f.point.frame = ++f.evidence.frame;
    ++f.point.total_frames;
    f.reject();
    f.evidence.valid = 1;
    f.evidence.tilt_spread_rad = std::numeric_limits<double>::quiet_NaN();
    f.reject();
    f.evidence.tilt_spread_rad = 0.;
    f.point.constraint = static_cast<LaunchConstraint>(255);
    f.reject();
}

void capture_position_correction()
{
    // At +0.8 m, the airborne hover requests -0.20 m/s². Replacing
    // that immediately with zero would imply +40 m/s³ at 200 Hz.
    for (double previous : {-.8, -.2, .2, .8}) {
        Frame f;
        f.evidence.hold_acceleration_mps2 = previous;
        f.accept();
        const double sign = std::copysign(1., previous);
        const double issued = previous - sign * .003;
        assert(f.report.flags == (OT_LAUNCH_ACTIVE | OT_LAUNCH_CAPTURE | OT_LAUNCH_PAUSE));
        assert(std::abs(f.report.acceleration_mps2 - issued) < 1.e-12);
        assert(std::abs(f.report.jerk_mps3 + sign * .6) < 1.e-12);
        assert(!f.state.paused && !f.state.slow_samples);
        assert(previous > 0. ? f.report.stop_m > 0. : f.report.stop_m == 0.);
        auto corrupted = f.report;
        corrupted.jerk_mps3 *= -1.;
        assert(!valid_launch_report(corrupted));
        corrupted = f.report;
        corrupted.flags &= ~static_cast<unsigned>(OT_LAUNCH_PAUSE);
        assert(!valid_launch_report(corrupted));

        f.evidence.hold_acceleration_mps2 = issued;
        f.advance(3); // a gap cannot provide three steps of jerk credit
        assert((f.report.flags & OT_LAUNCH_GAP) && f.state.paused);
        assert(std::abs(f.report.acceleration_mps2 - (issued - sign * .003)) < 1.e-12);
    }
    Frame partial;
    partial.evidence.hold_acceleration_mps2 = -.002;
    partial.accept();
    assert(partial.report.flags & OT_LAUNCH_CAPTURE);
    assert(partial.report.acceleration_mps2 == 0.);
    assert(std::abs(partial.report.jerk_mps3 - .4) < 1.e-12);
    partial.evidence.hold_acceleration_mps2 = 0.;
    partial.advance();
    assert(!(partial.report.flags & OT_LAUNCH_CAPTURE));
    assert(partial.report.acceleration_mps2 == .003);
    assert(std::abs(partial.report.reference_mps - .0000075) < 1.e-13);
    // A stale hold correction cannot interrupt an already moving ramp.
    partial.evidence.hold_acceleration_mps2 = -.002;
    partial.point.frame = ++partial.evidence.frame;
    ++partial.point.total_frames;
    partial.reject();
    Frame invalid;
    invalid.evidence.hold_acceleration_mps2 = .801;
    invalid.reject();
    invalid.evidence.hold_acceleration_mps2 = std::numeric_limits<double>::quiet_NaN();
    invalid.reject();
}

void abort_during_capture()
{
    // A compatible peer can request a stricter decision before this
    // lane would otherwise enter the capture on its first frame.
    Frame peer;
    peer.point.constraint = LaunchConstraint::Abort;
    peer.evidence.hold_acceleration_mps2 = .2;
    peer.accept();
    assert((peer.report.flags & OT_LAUNCH_PEER) && (peer.report.flags & OT_LAUNCH_ABORT));
    assert(!(peer.report.flags & OT_LAUNCH_CAPTURE));
    assert(peer.report.reference_mps == 0. && peer.report.acceleration_mps2 == 0.);

    OtRoute route{.count = 2u, .entry = OT_FROM_HOVER, .speed = 60., .launch = example_launch};
    route.fix[0].height = 12.;
    route.fix[1] = {.north = 4500., .height = 12.};
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK);
    for (double along : {-.8, .8}) {
        OtCursor cursor{};
        OtSetpoint target{};
        OtPosition p{.frame = 12u, .north = along, .altitude = 12., .launch = healthy(12u)};
        p.launch.hold_acceleration_mps2 = -.25 * along;
        assert(ot_follow(&plan, &cursor, &p, &target));
        assert(target.launch.flags & OT_LAUNCH_CAPTURE);
        assert(target.request.pause_transfer && target.phase == OT_DEPART);
        assert(target.speed == 0. && target.acceleration == target.launch.acceleration_mps2);
        p.launch.hold_acceleration_mps2 = target.acceleration;
        p.launch.frame = ++p.frame;
        p.brake = 1;
        assert(ot_follow(&plan, &cursor, &p, &target));
        assert(target.launch.flags & OT_LAUNCH_REQUESTED);
        assert((target.launch.flags & OT_LAUNCH_ABORT) &&
               !(target.launch.flags & OT_LAUNCH_CAPTURE));
        assert(!target.request.pause_transfer && target.phase == OT_HOLD && target.diverted);
        assert(cursor.entry_accel == 0. && cursor.entry_speed == 0.);
        assert(target.speed == 0. && target.acceleration == 0. && target.remaining == 0.);
    }
}

void pause_release_and_abort()
{
    Frame f;
    f.accept();
    f.point.along_mps = f.state.speed_mps = 19.;
    f.state.acceleration_mps2 = 1.1;
    f.point.height_loss_m = 1.;
    f.advance();
    assert((f.report.flags & OT_LAUNCH_HEIGHT) && (f.report.flags & OT_LAUNCH_PAUSE));
    assert(std::abs(f.report.acceleration_mps2 - 1.097) < 1.e-12);
    f.point.height_loss_m = .7;
    f.advance();
    assert(f.state.paused && !f.state.clear_samples);
    f.point.height_loss_m = .5;
    for (unsigned n = 1; n < 40; ++n) {
        f.advance();
        assert(f.state.paused && f.state.clear_samples == n);
    }
    f.evidence.repeated = 1;
    f.advance();
    assert(f.state.paused && f.state.clear_samples == 39u);
    f.evidence.repeated = 0;
    f.advance();
    assert(!f.state.paused && !f.state.slow_samples);
    f.evidence.allocation_limited = 1;
    f.advance();
    assert((f.report.flags & OT_LAUNCH_ALLOCATION) && f.state.paused);
    f.evidence.allocation_limited = 0;
    f.evidence.tilt_lag_rad = .121;
    f.advance();
    assert(f.report.flags & OT_LAUNCH_LAG);
    f.evidence.tilt_lag_rad = 0.;
    f.point.cross_track_m = -13.;
    f.advance();
    assert(f.report.flags & OT_LAUNCH_CORRIDOR);
    f.point.cross_track_m = 0.;
    f.evidence.combined_fraction = .72;
    f.evidence.climb_mps = -.60;
    const auto previous = f.state;
    f.advance();
    assert((f.report.flags & OT_LAUNCH_SUPPORT) && (f.report.flags & OT_LAUNCH_ABORT));
    assert(f.state.speed_mps == previous.speed_mps &&
           f.state.acceleration_mps2 == previous.acceleration_mps2);
    f.reject(); // abort ends this departure
}

void remaining_authority()
{
    Frame f;
    f.accept();
    f.point.along_mps = 10.;
    f.state.speed_mps = 13.7;
    f.state.acceleration_mps2 = .6;
    f.advance();
    assert((f.report.flags & OT_LAUNCH_LEAD) && f.report.acceleration_mps2 < .6);
    f.state.stalled_samples = 499;
    f.advance();
    assert((f.report.flags & OT_LAUNCH_NO_PROGRESS) && (f.report.flags & OT_LAUNCH_ABORT));

    Frame delayed;
    delayed.accept();
    delayed.state.total_frames = delayed.point.total_frames = 8999u;
    delayed.advance();
    assert((delayed.report.flags & OT_LAUNCH_TIMEOUT) && (delayed.report.flags & OT_LAUNCH_ABORT));

    Frame fast;
    fast.accept();
    fast.point.along_mps = 82.;
    fast.advance();
    assert((fast.report.flags & OT_LAUNCH_SPEED) && (fast.report.flags & OT_LAUNCH_DISTANCE));
    assert(fast.report.stop_m == -1. && (fast.report.flags & OT_LAUNCH_ABORT));

    Frame m;
    m.accept();
    m.state.speed_mps = m.point.along_mps = 30.;
    m.state.acceleration_mps2 = 1.;
    OtBrake b{};
    assert(ot_brake(30., 1., 0., &b));
    m.point.reserve_m = 40.;
    m.point.straight_remaining_m = b.stop_distance + 15. + .001;
    m.advance();
    assert((m.report.flags & OT_LAUNCH_DISTANCE) && (m.report.flags & OT_LAUNCH_ABORT));
    assert(m.report.reference_mps == 30. && m.report.acceleration_mps2 == 1.);
}

void wing_evidence()
{
    Frame f;
    f.ready();
    f.evidence.wing_established = 0;
    f.advance();
    assert(!f.report.stable_samples && !(f.report.flags & OT_LAUNCH_ACQUIRED));
    f.evidence.wing_established = 1;
    f.advance();
    assert(f.state.stable_samples == 1);
    f.evidence.repeated = 1;
    f.advance();
    assert(f.state.stable_samples == 1);
    f.evidence.repeated = 0;
    f.point.along_mps = 57.99;
    f.advance();
    assert(!f.state.stable_samples);
    f.point.along_mps = 60.;
    f.state.stable_samples = 19;
    f.point.constraint = LaunchConstraint::Wait;
    f.advance();
    assert(f.state.stable_samples == 19 && (f.report.flags & OT_LAUNCH_PEER));
    f.point.constraint = LaunchConstraint::Guard;
    f.advance();
    assert(!f.state.stable_samples && (f.report.flags & OT_LAUNCH_GUARD));
    f.point.constraint = LaunchConstraint::Local;
    for (unsigned n = 1; n <= 20; ++n) {
        f.advance();
        assert(f.report.stable_samples == n);
        assert(bool(f.report.flags & OT_LAUNCH_ACQUIRED) == (n == 20));
    }
    auto corrupted = f.report;
    corrupted.flags |= OT_LAUNCH_ABORT;
    assert(!valid_launch_report(corrupted));
    corrupted = f.report;
    corrupted.reference_mps += .1;
    assert(!valid_launch_report(corrupted));
    assert(wing_ready(OT_WING, 0, 1., .95, .90));
    assert(!wing_ready(OT_WING, OT_FLOW_LIMIT, 1., .95, .90));
    assert(!wing_ready(OT_WING, OT_ENERGY_DEFICIT, 1., .95, .90));
    assert(!wing_ready(OT_RELOAD, 0, 1., .95, .90));
}

void geometry_and_return()
{
    OtRoute route{.count = 2u,
                  .entry = OT_FROM_HOVER,
                  .speed = 60.,
                  .approach = {.6, .4, .5, 0.},
                  .launch = example_launch};
    route.fix[0].height = 12.;
    route.fix[1] = {.north = 4500., .height = 12.};
    OtPlan plan{};
    assert(ot_plan(&route, &plan) == OT_PLAN_OK);
    assert(std::abs(plan.takeoff_distance - 1330.) < 1.e-10);
    route.entry = OT_FROM_CRUISE;
    assert(ot_plan(&route, &plan) == OT_PLAN_INPUT);
    route.entry = OT_FROM_HOVER;
    route.launch.max_lead_mps = 0.;
    assert(ot_plan(&route, &plan) == OT_PLAN_INPUT);
    route.launch = example_launch;
    route.fix[1].north = 4435.;
    assert(ot_plan(&route, &plan) == OT_PLAN_LENGTH);
    assert(plan.leg[0].length == 4500.);

    OtCursor cursor{};
    OtSetpoint target{};
    OtPosition p{.frame = 7800u, .altitude = 12.};
    assert(!ot_follow(&plan, &cursor, &p, &target)); // missing measurements
    p.launch = healthy(p.frame);
    assert(ot_follow(&plan, &cursor, &p, &target));
    cursor.clock = cursor.launch.total_frames = 7800;
    cursor.launch.speed_mps = cursor.launch.progress_speed_mps = 60.;
    cursor.launch.stable_samples = 19;
    p.launch.frame = ++p.frame;
    p.launch.wing_established = 1;
    p.launch.axial_mps = 62.;
    p.vn = 62.;
    p.north = 1320.;
    auto normal = cursor;
    // The measured arrival gate at 62 m/s is already inside departure.
    assert(ot_follow(&plan, &cursor, &p, &target));
    assert(target.launch.reserve_m < 0. && (target.launch.flags & OT_LAUNCH_DISTANCE));
    assert((target.launch.flags & OT_LAUNCH_ABORT) && !(target.launch.flags & OT_LAUNCH_ACQUIRED));
    assert(!target.approach.flags && target.diverted && target.phase == OT_BRAKE);
    assert(target.speed == 60. && target.acceleration == 0.);
    p.vn = 60.;
    assert(ot_follow(&plan, &normal, &p, &target));
    assert(target.phase == OT_ENROUTE && (target.launch.flags & OT_LAUNCH_ACQUIRED));
    assert(target.approach.flags == OT_APPROACH_MONITORING);
    p.frame++;
    p.launch = {};
    assert(ot_follow(&plan, &normal, &p, &target) && !target.launch.flags);
}

void smooth_speed_capture()
{
    Frame f;
    f.accept();
    f.point.along_mps = 60.;
    // Last fractional interval of a jerk-limited ramp, checked without
    // a run from hover or any time propagation of a flight model.
    f.state.acceleration_mps2 = .0012;
    f.state.speed_mps = 60. - .0012 * .0012 / 1.2;
    f.advance();
    assert(f.report.reference_mps == 60. && f.report.acceleration_mps2 == 0.);
    assert(std::abs(f.report.jerk_mps3 + .24) < 1.e-10);

    // Just more than one tick of release. Rounding the small residual
    // directly to zero would require 0.60000001 m/s^3.
    Frame extra;
    extra.accept();
    extra.point.along_mps = 60.;
    extra.state.acceleration_mps2 = .00300000005;
    extra.state.speed_mps = 60. - .00300000005 * .00300000005 / 1.2;
    extra.advance();
    assert(extra.report.acceleration_mps2 > 0.);
    assert(std::abs(extra.report.jerk_mps3 + .6) < 1.e-10);
    extra.advance();
    assert(extra.report.reference_mps == 60. && extra.report.acceleration_mps2 == 0.);
}
} // namespace

int main()
{
    timing_and_acceleration();
    capture_position_correction();
    abort_during_capture();
    pause_release_and_abort();
    remaining_authority();
    wing_evidence();
    geometry_and_return();
    smooth_speed_capture();
}
