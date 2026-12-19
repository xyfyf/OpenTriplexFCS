// SPDX-License-Identifier: GPL-3.0-or-later
// 空中悬停到固定翼 / The measured departure runs independently in each
// lane. Distance, time, support and tracking are separate evidence.
#include "DepartureInternal.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
using namespace departure;
constexpr unsigned warnings = OT_LAUNCH_HEIGHT | OT_LAUNCH_SINK | OT_LAUNCH_SUPPORT |
                              OT_LAUNCH_LAG | OT_LAUNCH_CORRIDOR | OT_LAUNCH_ALLOCATION;
constexpr unsigned hard_stop = OT_LAUNCH_NO_PROGRESS | OT_LAUNCH_DISTANCE | OT_LAUNCH_SPEED |
                               OT_LAUNCH_TIMEOUT | OT_LAUNCH_REQUESTED;
constexpr double hold_limit = .8; // m/s², same bound as airborne position hold
constexpr double hold_step = jerk * F11_DT;

bool between(double value, double a, double b) noexcept
{
    return value >= a && value <= b;
}

double release_hold(double prior) noexcept
{
    // 位置环交接 / A small remaining correction can reach zero in this
    // interval. Never spend the remainder on forward acceleration too.
    return prior - std::clamp(prior, -hold_step, hold_step);
}

bool valid_capture(const OtLaunchReport& report) noexcept
{
    const double current = report.acceleration_mps2;
    const double previous = current - report.jerk_mps3 * F11_DT;
    return (report.flags & OT_LAUNCH_PAUSE) &&
           !(report.flags & (OT_LAUNCH_ABORT | OT_LAUNCH_ACQUIRED | OT_LAUNCH_LEAD)) &&
           report.reference_mps == 0. && !report.stable_samples &&
           between(current, -hold_limit, hold_limit) && report.jerk_mps3 != 0. &&
           (current == 0. || std::signbit(current) != std::signbit(report.jerk_mps3)) &&
           std::abs(previous) <= hold_limit + 1.e-12 &&
           std::abs(release_hold(previous) - current) <= 1.e-12;
}

bool input_valid(const OtLaunchLimits& limits, const LaunchPoint& p, const OtLaunchEvidence& e,
                 const OtLaunchState& s) noexcept
{
    if (!valid_launch_limits(limits, OT_FROM_HOVER) || limits.max_lead_mps == 0. ||
        !between(p.plan_speed_mps, 40., 75.) || !valid_reference(s, p.plan_speed_mps) ||
        !between(p.along_mps, -150., 150.) || !between(p.cross_track_m, -150., 150.) ||
        !between(p.height_loss_m, -100., 100.) ||
        !between(p.straight_remaining_m, -50000., 50000.) ||
        !between(p.reserve_m, -50000., 50000.) || p.reserve_m > p.straight_remaining_m ||
        p.total_frames > 100000u || p.elapsed_frames > 200u || p.elapsed_frames > p.total_frames)
        return false;
    if (p.constraint > LaunchConstraint::Guard)
        return false;
    if (!between(e.hold_acceleration_mps2, -hold_limit, hold_limit) ||
        (e.hold_acceleration_mps2 != 0. &&
         (s.speed_mps != 0. || s.acceleration_mps2 != 0. || s.stable_samples)))
        return false;
    if (s.initialized ? (!p.elapsed_frames || p.frame - s.frame != p.elapsed_frames ||
                         s.total_frames != p.total_frames - p.elapsed_frames)
                      : p.total_frames != 0u)
        return false;
    return e.valid == 1u && e.frame == p.frame && e.can_support <= 1u && e.wing_established <= 1u &&
           e.allocation_limited <= 1u && e.repeated <= 1u && between(e.climb_mps, -30., 30.) &&
           between(e.combined_fraction, -4., 5.) && between(e.tilt_lag_rad, 0., F11_HALF_PI) &&
           between(e.tilt_spread_rad, 0., F11_HALF_PI) && between(e.axial_mps, 0., 100.);
}

void measure(const OtLaunchLimits& limits, const LaunchPoint& point,
             const OtLaunchEvidence& evidence, OtLaunchReport& out) noexcept
{
    if (point.height_loss_m >= limits.height_loss_m)
        out.flags |= OT_LAUNCH_HEIGHT;
    if (evidence.climb_mps <= -limits.sink_mps)
        out.flags |= OT_LAUNCH_SINK;
    if (evidence.combined_fraction < .90 || !evidence.can_support)
        out.flags |= OT_LAUNCH_SUPPORT;
    if (evidence.tilt_lag_rad > .12 || evidence.tilt_spread_rad > .045)
        out.flags |= OT_LAUNCH_LAG;
    if (std::abs(point.cross_track_m) > 12.)
        out.flags |= OT_LAUNCH_CORRIDOR;
    if (evidence.allocation_limited)
        out.flags |= OT_LAUNCH_ALLOCATION;
    if (point.elapsed_frames > 1u)
        out.flags |= OT_LAUNCH_GAP;
    if (evidence.axial_mps > 78. || point.along_mps > point.plan_speed_mps + 4. ||
        point.along_mps < -4.)
        out.flags |= OT_LAUNCH_SPEED;
    if (point.total_frames >= timeout)
        out.flags |= OT_LAUNCH_TIMEOUT;
    if (point.request_return)
        out.flags |= OT_LAUNCH_REQUESTED;
    if (point.constraint == LaunchConstraint::Guard)
        out.flags |= OT_LAUNCH_GUARD;
    else if (point.constraint != LaunchConstraint::Local)
        out.flags |= OT_LAUNCH_PEER;
    if (point.constraint == LaunchConstraint::Abort)
        out.flags |= OT_LAUNCH_ABORT;

    // A single severe excursion has priority over the persistence timers.
    if (point.height_loss_m >= 2. * limits.height_loss_m ||
        evidence.climb_mps <= -2. * limits.sink_mps || std::abs(point.cross_track_m) > 35. ||
        (evidence.combined_fraction < .75 && evidence.climb_mps < -.5))
        out.flags |= OT_LAUNCH_ABORT;
}

void pause_or_resume(const OtLaunchLimits& limits, const LaunchPoint& point,
                     const OtLaunchEvidence& e, OtLaunchState& state, OtLaunchReport& out) noexcept
{
    const bool gap = (out.flags & OT_LAUNCH_GAP) != 0;
    if (gap) {
        // No elapsed sample may substitute for consecutive good readings.
        state.clear_samples = state.stable_samples = 0;
        state.stalled_samples = state.slow_samples = 0;
    }
    if (out.flags & (warnings | OT_LAUNCH_GAP)) {
        state.paused = 1;
        state.clear_samples = 0;
        if (!gap)
            state.slow_samples = std::min(warning_limit, state.slow_samples + 1u);
    } else if (state.paused) {
        const bool good = point.height_loss_m < .6 * limits.height_loss_m &&
                          e.climb_mps > -.5 * limits.sink_mps && e.combined_fraction >= .94 &&
                          e.tilt_lag_rad <= .08 && e.tilt_spread_rad <= .030 &&
                          std::abs(point.cross_track_m) <= 8.;
        if (!good)
            state.clear_samples = 0u;
        else if (!e.repeated)
            ++state.clear_samples;
        if (state.clear_samples == clear_dwell)
            state.paused = state.slow_samples = state.clear_samples = 0;
        else if (!good)
            state.slow_samples = std::min(warning_limit, state.slow_samples + 1u);
    }
    // A peer pause shapes this reference, but cannot start a second
    // local recovery timer which could hold both lanes indefinitely.
    if (state.paused || point.constraint == LaunchConstraint::Pause)
        out.flags |= OT_LAUNCH_PAUSE;
    if (state.slow_samples == warning_limit)
        out.flags |= OT_LAUNCH_TIMEOUT;
}

void progress(const LaunchPoint& point, OtLaunchState& state, OtLaunchReport& out) noexcept
{
    const double observed = std::max(0., point.along_mps);
    // Track net gain, not instantaneous acceleration. Alternating noise
    // around the same value cannot repeatedly reset this high-water mark.
    if (!state.initialized || observed >= state.progress_speed_mps + .25) {
        state.progress_speed_mps = observed;
        state.stalled_samples = 0;
    } else if (point.elapsed_frames == 1u && state.speed_mps - observed >= 1.5 &&
               !(out.flags & OT_LAUNCH_PAUSE)) {
        state.stalled_samples = std::min(stalled_limit, state.stalled_samples + 1u);
    } else
        state.stalled_samples = 0;
    if (state.stalled_samples == stalled_limit)
        out.flags |= OT_LAUNCH_NO_PROGRESS;
}

bool distance_available(const LaunchPoint& point, const OtLaunchState& state,
                        OtLaunchReport& out) noexcept
{
    if (!stop_demand(state, point.along_mps, out.stop_m))
        return false;
    if (out.stop_m < 0. || point.straight_remaining_m <= out.stop_m || point.reserve_m <= 0.)
        out.flags |= OT_LAUNCH_DISTANCE;
    return true;
}

void qualify_cruise(const LaunchPoint& point, const OtLaunchEvidence& evidence,
                    OtLaunchState& state, OtLaunchReport& out) noexcept
{
    const bool stable =
        !(out.flags & (OT_LAUNCH_ABORT | OT_LAUNCH_PAUSE | OT_LAUNCH_GAP | OT_LAUNCH_GUARD)) &&
        state.speed_mps == point.plan_speed_mps && state.acceleration_mps2 == 0. &&
        evidence.wing_established && std::abs(point.along_mps - point.plan_speed_mps) <= 2. &&
        std::abs(point.height_loss_m) <= .75 && std::abs(evidence.climb_mps) <= .5 &&
        std::abs(point.cross_track_m) <= 6. && evidence.combined_fraction >= .94;
    if (!stable)
        state.stable_samples = 0u;
    else if (!evidence.repeated)
        state.stable_samples = std::min(release_dwell, state.stable_samples + 1u);
    if (state.stable_samples == release_dwell && point.constraint == LaunchConstraint::Wait)
        --state.stable_samples;
    if (state.stable_samples == release_dwell)
        out.flags |= OT_LAUNCH_ACQUIRED;
}
} // namespace

bool valid_launch_limits(const OtLaunchLimits& p, unsigned entry) noexcept
{
    if (p.max_lead_mps == 0. && p.extra_straight_s == 0. && p.height_loss_m == 0. &&
        p.sink_mps == 0.)
        return entry <= OT_FROM_CRUISE;
    return entry == OT_FROM_HOVER && between(p.max_lead_mps, 2., 8.) &&
           between(p.extra_straight_s, 2., 8.) && between(p.height_loss_m, .5, 2.) &&
           between(p.sink_mps, .4, 1.5);
}

bool valid_launch_report(const OtLaunchReport& r) noexcept
{
    if (!r.flags)
        return !r.stable_samples && !r.slow_samples && !r.stalled_samples && r.along_mps == 0. &&
               r.lead_mps == 0. && r.reference_mps == 0. && r.acceleration_mps2 == 0. &&
               r.jerk_mps3 == 0. && r.height_loss_m == 0. && r.climb_mps == 0. &&
               r.combined_fraction == 0. && r.tilt_lag_rad == 0. && r.tilt_spread_rad == 0. &&
               r.reserve_m == 0. && r.stop_m == 0. && r.straight_remaining_m == 0.;
    constexpr unsigned known = (OT_LAUNCH_CAPTURE << 1u) - 1u;
    if (!(r.flags & OT_LAUNCH_ACTIVE) || (r.flags & ~known) ||
        r.stable_samples > departure::release_dwell || r.slow_samples > departure::warning_limit ||
        r.stalled_samples > departure::stalled_limit || !between(r.along_mps, -150., 150.) ||
        !between(r.reference_mps, 0., 75.) || r.lead_mps != r.reference_mps - r.along_mps ||
        ((r.flags & OT_LAUNCH_CAPTURE) ? !valid_capture(r)
                                       : !between(r.acceleration_mps2, 0., departure::peak)) ||
        std::abs(r.jerk_mps3) > departure::jerk + 1.e-10 || !std::isfinite(r.jerk_mps3) ||
        !between(r.height_loss_m, -100., 100.) || !between(r.climb_mps, -30., 30.) ||
        !between(r.combined_fraction, -4., 5.) || !between(r.tilt_lag_rad, 0., F11_HALF_PI) ||
        !between(r.tilt_spread_rad, 0., F11_HALF_PI) ||
        !between(r.straight_remaining_m, -50000., 50000.) ||
        !between(r.reserve_m, -50000., r.straight_remaining_m) ||
        !(r.stop_m == -1. || between(r.stop_m, 0., 5040.)))
        return false;
    const bool shortage = r.stop_m < 0. || r.reserve_m <= 0. || r.straight_remaining_m <= r.stop_m;
    if (shortage != bool(r.flags & OT_LAUNCH_DISTANCE) ||
        (r.flags & hard_stop && !(r.flags & OT_LAUNCH_ABORT)) ||
        (r.flags & (warnings | OT_LAUNCH_GAP) && !(r.flags & OT_LAUNCH_PAUSE)) ||
        (r.flags & OT_LAUNCH_GUARD && r.stable_samples) ||
        bool(r.flags & OT_LAUNCH_ACQUIRED) != (r.stable_samples == departure::release_dwell))
        return false;
    return !r.stable_samples ||
           (!(r.flags & (OT_LAUNCH_ABORT | OT_LAUNCH_PAUSE)) && r.acceleration_mps2 == 0. &&
            std::abs(r.lead_mps) <= 2. && std::abs(r.height_loss_m) <= .75 &&
            std::abs(r.climb_mps) <= .5 && r.combined_fraction >= .94);
}

bool update_departure(const OtLaunchLimits& limits, const LaunchPoint& point,
                      const OtLaunchEvidence& evidence, OtLaunchState& state,
                      OtLaunchReport& report) noexcept
{
    if (!input_valid(limits, point, evidence, state))
        return false;
    auto next = state;
    OtLaunchReport out{.flags = OT_LAUNCH_ACTIVE,
                       .along_mps = point.along_mps,
                       .height_loss_m = point.height_loss_m,
                       .climb_mps = evidence.climb_mps,
                       .combined_fraction = evidence.combined_fraction,
                       .tilt_lag_rad = evidence.tilt_lag_rad,
                       .tilt_spread_rad = evidence.tilt_spread_rad,
                       .reserve_m = point.reserve_m,
                       .straight_remaining_m = point.straight_remaining_m};
    measure(limits, point, evidence, out);
    pause_or_resume(limits, point, evidence, next, out);
    progress(point, next, out);
    next.initialized = 1u;
    next.frame = point.frame;
    next.total_frames = point.total_frames;

    // Positive carry-over may need additional room before it can die
    // away. A negative correction gets no credit against stopping demand.
    // This conservative calculation is never used as a brake command.
    const double hold = evidence.hold_acceleration_mps2;
    auto stopping = next;
    stopping.acceleration_mps2 = std::max(stopping.acceleration_mps2, hold);
    if (!distance_available(point, stopping, out))
        return false;
    if (out.flags & hard_stop)
        out.flags |= OT_LAUNCH_ABORT;

    if (hold != 0. && !(out.flags & OT_LAUNCH_ABORT)) {
        // The first route observation has zero route age, but is still
        // one publication after the hold. A missing lane may rejoin
        // using this same last publication, never multiple jerk steps.
        out.flags |= OT_LAUNCH_CAPTURE | OT_LAUNCH_PAUSE;
        out.acceleration_mps2 = release_hold(hold);
        out.jerk_mps3 = (out.acceleration_mps2 - hold) / F11_DT;
    } else if (!(out.flags & OT_LAUNCH_ABORT) && point.elapsed_frames == 1u) {
        const double cap = std::max(0., point.along_mps) + limits.max_lead_mps;
        if (cap < point.plan_speed_mps &&
            next.speed_mps +
                    next.acceleration_mps2 * next.acceleration_mps2 / (2. * departure::jerk) +
                    next.acceleration_mps2 * F11_DT >=
                cap - 1.e-5)
            out.flags |= OT_LAUNCH_LEAD;
        if (!departure::step_reference(next, point.plan_speed_mps, cap, F11_DT, out) ||
            !distance_available(point, next, out))
            return false;
        // Do not spend the last stopping margin by accelerating once more.
        if (out.flags & OT_LAUNCH_DISTANCE) {
            next.speed_mps = state.speed_mps;
            next.acceleration_mps2 = state.acceleration_mps2;
            out.jerk_mps3 = 0.;
            out.flags |= OT_LAUNCH_ABORT;
        }
    }
    qualify_cruise(point, evidence, next, out);
    next.finished = bool(out.flags & (OT_LAUNCH_ACQUIRED | OT_LAUNCH_ABORT));
    out.reference_mps = next.speed_mps;
    out.lead_mps = next.speed_mps - point.along_mps;
    // An abort takes priority over position capture. Only feed the
    // actual ramp to the tangent stop, never its signed hold correction.
    if (!(out.flags & OT_LAUNCH_CAPTURE))
        out.acceleration_mps2 = next.acceleration_mps2;
    out.stable_samples = next.stable_samples;
    out.stalled_samples = next.stalled_samples;
    out.slow_samples = next.slow_samples;
    if (!valid_launch_report(out))
        return false;
    state = next;
    report = out;
    return true;
}
} // namespace opentriplex
