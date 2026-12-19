// SPDX-License-Identifier: GPL-3.0-or-later
// 按剩余距离闭环减速 / Reference shaping on the last straight.
// Braking is positive in this file. Route acceleration has the opposite sign.
#include "FinalApproach.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double sample_s = .005;
constexpr double capture_speed_mps = 1.25;
constexpr unsigned known_flags = OT_APPROACH_MONITORING | OT_APPROACH_ACTIVE | OT_APPROACH_FAST |
                                 OT_APPROACH_RESERVE_USED | OT_APPROACH_MAX_BRAKE |
                                 OT_APPROACH_OVERRUN | OT_APPROACH_RESTRICTED | OT_APPROACH_PAUSED |
                                 OT_APPROACH_UNREACHABLE | OT_APPROACH_PEER_PAUSE;

bool between(double value, double low, double high) noexcept
{
    return value >= low && value <= high;
}

bool valid_state(const OtApproachLimits& limits, const ApproachPoint& p,
                 const OtApproachState& s) noexcept
{
    if (!valid_approach(limits, p.plan_speed_mps) || !between(p.along_mps, -150., 150.) ||
        !between(p.remaining_m, -50000., 50000.) || s.active > 1u || s.restricted > 1u ||
        (p.pause_by_peer && !p.pause_braking) || s.shortage_samples > approach_shortage_dwell ||
        (s.shortage_samples == approach_shortage_dwell && !s.restricted))
        return false;
    if (!s.active)
        return p.elapsed_s == 0. && !s.restricted && s.speed_mps == 0. && s.braking_mps2 == 0. &&
               s.last_along_mps == 0. && s.measured_braking_mps2 == 0. &&
               s.hold_acceleration_mps2 == 0. && !s.shortage_samples;
    return between(p.elapsed_s, sample_s, 1.) && between(s.last_along_mps, -150., 150.) &&
           between(s.hold_acceleration_mps2, -.8, .8) &&
           (s.speed_mps == 0. || s.hold_acceleration_mps2 == 0.) &&
           between(s.measured_braking_mps2, 0., limits.deceleration_mps2) &&
           between(s.speed_mps, 0., p.plan_speed_mps) &&
           stopping_distance(limits, s.speed_mps, s.braking_mps2).has_value();
}

struct Step {
    double speed, braking, distance;
};

// Constant jerk over a single interval. A step must leave enough speed
// to release its end braking at maximum positive longitudinal jerk.
Step advance(double speed, double initial, double final, double dt) noexcept
{
    const double next = speed - .5 * (initial + final) * dt;
    const double travel = dt * (speed - dt * (2. * initial + final) / 6.);
    return {std::max(0., next), final, travel};
}

std::optional<double> distance_after_step(const OtApproachLimits& limits, const Step& step) noexcept
{
    const auto continuation = stopping_distance(limits, step.speed, step.braking);
    if (!continuation)
        return std::nullopt;
    return step.distance + continuation->motion_m;
}

bool shape_speed(const OtApproachLimits& limits, double dt, double room, OtApproachState& state,
                 OtApproachReport& report) noexcept
{
    const double speed = state.speed_mps;
    const double brake = state.braking_mps2;
    const double jerk = limits.jerk_mps3;
    // The two algebraically equivalent release tests can differ by an
    // ulp at the last sample. Require both the speed and jerk budgets.
    if (speed <= .5 * dt * brake + 1.e-12 && brake <= jerk * dt + 1.e-12) {
        // Complete a shortened terminal release within this frame.
        // v >= b²/(2J) was checked at entry, hence 2v/b >= b/J.
        state.speed_mps = state.braking_mps2 = 0.;
        report.jerk_mps3 = -brake / dt;
        return true;
    }

    const double half = .5 * jerk * dt;
    const double radicand = 2. * jerk * std::max(0., speed - .5 * dt * brake);
    const double release_bound = radicand / (std::sqrt(half * half + radicand) + half);
    double low = std::max(0., brake - jerk * dt);
    double high = std::min({brake + jerk * dt, limits.deceleration_mps2, release_bound});
    if (high + 1.e-10 < low)
        return false;
    high = std::max(high, low);
    const auto needed = [&](double candidate) {
        return distance_after_step(limits, advance(speed, brake, candidate, dt));
    };
    const auto shortest = needed(high);
    const auto longest = needed(low);
    if (!shortest || !longest)
        return false;
    // A measured stop just short of the target must not strand the
    // reference at a tiny positive speed forever. Finish the S-curve,
    // then let the bounded hover loop close the last position error.
    if (room <= *shortest || speed <= .20) {
        report.flags |= OT_APPROACH_MAX_BRAKE;
    } else if (room >= *longest) {
        high = low;
    } else {
        // Monotone in terminal braking. Select the least braking whose
        // analytic continuation fits. Bound work to 18 evaluations.
        for (unsigned i = 0; i < 18; ++i) {
            const double mid = .5 * (high + low);
            const auto required = needed(mid);
            if (!required)
                return false;
            if (*required > room)
                low = mid;
            else
                high = mid;
        }
    }
    const auto next = advance(speed, brake, high, dt);
    state.braking_mps2 = next.braking;
    state.speed_mps = next.speed;
    report.jerk_mps3 = (next.braking - brake) / dt;
    return true;
}

// A pause removes braking rather than resetting the speed target.
// If braking runs out mid-frame, integrate only the decelerating part.
// The reported jerk is the average over the whole observation interval.
bool release_braking(const OtApproachLimits& limits, double dt, OtApproachState& state,
                     OtApproachReport& report) noexcept
{
    const double initial = state.braking_mps2;
    const double duration = std::min(dt, initial / limits.jerk_mps3);
    const double final =
        initial <= limits.jerk_mps3 * dt + 1.e-12 ? 0. : initial - limits.jerk_mps3 * dt;
    const double loss = .5 * (initial + final) * duration;
    state.speed_mps = std::max(0., state.speed_mps - loss);
    if (final == 0. && state.speed_mps <= 1.e-12)
        state.speed_mps = 0.;
    state.braking_mps2 = final;
    report.jerk_mps3 = (final - initial) / dt;
    return stopping_distance(limits, state.speed_mps, final).has_value();
}

// Estimate braking from a time difference, never from a requested
// acceleration alone. Positive acceleration offers no stopping credit.
double measured_braking(const OtApproachLimits& limits, const ApproachPoint& point,
                        const OtApproachState& state) noexcept
{
    if (!state.active || point.elapsed_s != sample_s || point.along_mps <= 0.)
        return 0.;
    const double slope = (state.last_along_mps - point.along_mps) / point.elapsed_s;
    const double observed = std::clamp(slope, -limits.deceleration_mps2, limits.deceleration_mps2);
    const double gain = point.elapsed_s / (.15 + point.elapsed_s);
    const double estimate =
        state.measured_braking_mps2 + gain * (observed - state.measured_braking_mps2);
    const double releasable = std::sqrt(2. * limits.jerk_mps3 * point.along_mps);
    return std::clamp(estimate, 0., std::min(state.braking_mps2, releasable));
}

bool insufficient_motion_room(const OtApproachReport& report) noexcept
{
    // Near a captured hover a centimetre of position error can put the
    // reference just past the endpoint. Leave that correction to HOLD.
    // The separate overrun and excessive-speed checks remain effective.
    const bool captured = report.reference_speed_mps == 0. && report.along_mps <= capture_speed_mps;
    return !captured && report.remaining_m < report.motion_m;
}

void monitor_room(bool entry, double elapsed, OtApproachState& state,
                  OtApproachReport& out) noexcept
{
    const bool shortfall = insufficient_motion_room(out);
    if (shortfall)
        out.flags |= OT_APPROACH_UNREACHABLE;
    if (shortfall && (entry || elapsed == sample_s))
        state.shortage_samples = std::min(approach_shortage_dwell, state.shortage_samples + 1u);
    else
        state.shortage_samples = 0;
    out.shortage_samples = state.shortage_samples;
    if ((entry && shortfall) || state.shortage_samples == approach_shortage_dwell ||
        (out.flags & (OT_APPROACH_FAST | OT_APPROACH_OVERRUN)) ||
        (out.remaining_m <= 0. && out.along_mps > capture_speed_mps))
        state.restricted = 1u;
    if (state.restricted)
        out.flags |= OT_APPROACH_RESTRICTED;
}

// Check the range of every admissible profile, without assuming any
// specific response time or credit from the previous braking sample.
bool plausible_distances(const OtApproachReport& r) noexcept
{
    constexpr double tolerance = 1.e-8;
    const double v = std::max(0., r.along_mps);
    const double response = r.stopping_m - r.motion_m;
    // Instantaneous full braking is a lower bound. The longest ramped
    // stop starts unbraked at 0.6 m/s² and 0.2 m/s³. Its trapezoidal
    // expression also bounds the shorter triangular case from above.
    if (r.motion_m + tolerance < v * v / 2.4 || r.motion_m > .5 * v * (v / .60 + 3.) + tolerance ||
        !between(response, 0., 2. * v + tolerance) ||
        (v == 0. && (r.stopping_m != 0. || r.measured_braking_mps2 != 0.)))
        return false;
    const double low = std::max({40., v, r.reference_speed_mps});
    const double high = std::max(75., v);
    const double gate = r.gate_m - hover_capture_m;
    return gate + tolerance >= r.stopping_m && gate + tolerance >= .5 * low * (low / 1.2 + 2.) &&
           gate <= .5 * high * (high / .60 + 3.) + 2. * high + tolerance;
}
} // namespace

bool valid_approach_report(const OtApproachReport& report) noexcept
{
    const auto flags = report.flags;
    if ((flags & ~known_flags) || !between(report.along_mps, -150., 150.) ||
        !between(report.remaining_m, -50000., 50000.) || !between(report.gate_m, 0., 21000.) ||
        !between(report.stopping_m, 0., 21000.) || !between(report.reference_speed_mps, 0., 75.) ||
        !between(report.braking_mps2, 0., 1.2) || !between(report.measured_braking_mps2, 0., 1.2) ||
        !between(report.jerk_mps3, -.60000001, .60000001) ||
        !between(report.motion_m, 0., report.stopping_m) ||
        report.shortage_samples > approach_shortage_dwell ||
        report.margin_m != report.remaining_m - report.stopping_m)
        return false;
    if (!flags)
        return report.along_mps == 0. && report.remaining_m == 0. && report.gate_m == 0. &&
               report.stopping_m == 0. && report.reference_speed_mps == 0. &&
               report.braking_mps2 == 0. && report.measured_braking_mps2 == 0. &&
               report.jerk_mps3 == 0. && !report.shortage_samples;
    if (!(flags & OT_APPROACH_MONITORING) || !plausible_distances(report) ||
        bool(flags & OT_APPROACH_RESERVE_USED) != (report.margin_m < 0.) ||
        bool(flags & OT_APPROACH_OVERRUN) != (report.remaining_m < -3.) ||
        ((flags & OT_APPROACH_FAST) &&
         report.along_mps <= std::max(40., report.reference_speed_mps)) ||
        (!(flags & OT_APPROACH_FAST) && report.along_mps > 80.))
        return false;
    if (!(flags & OT_APPROACH_ACTIVE))
        return !(flags & ~static_cast<unsigned>(OT_APPROACH_MONITORING | OT_APPROACH_FAST)) &&
               report.remaining_m > report.gate_m && report.reference_speed_mps >= 40. &&
               report.braking_mps2 == 0. && report.jerk_mps3 == 0. &&
               report.measured_braking_mps2 == 0. && !report.shortage_samples;

    const bool paused = flags & OT_APPROACH_PAUSED;
    const bool stopped = report.reference_speed_mps == 0.;
    const bool shortfall = insufficient_motion_room(report);
    if (bool(flags & OT_APPROACH_UNREACHABLE) != shortfall ||
        (!shortfall && report.shortage_samples) || ((flags & OT_APPROACH_PEER_PAUSE) && !paused) ||
        (stopped && (paused || report.braking_mps2 != 0.)) ||
        (paused && ((flags & OT_APPROACH_MAX_BRAKE) || report.jerk_mps3 > 0. ||
                    (report.braking_mps2 > 0. && report.jerk_mps3 == 0.))) ||
        report.braking_mps2 * report.braking_mps2 > 1.2 * report.reference_speed_mps + 1.e-10 ||
        report.measured_braking_mps2 * report.measured_braking_mps2 >
            1.2 * std::max(0., report.along_mps) + 1.e-10)
        return false;
    const bool restrict = (flags & (OT_APPROACH_OVERRUN | OT_APPROACH_FAST)) ||
                          report.shortage_samples == approach_shortage_dwell ||
                          (report.remaining_m <= 0. && report.along_mps > capture_speed_mps);
    return !restrict || (flags & OT_APPROACH_RESTRICTED);
}

bool update_approach(const OtApproachLimits& limits, const ApproachPoint& point,
                     OtApproachState& state, OtApproachReport& report) noexcept
{
    if (!valid_state(limits, point, state))
        return false;
    const double forward = std::max(0., point.along_mps);
    const double credit = measured_braking(limits, point, state);
    const auto measured = stopping_distance(limits, forward, credit);
    const auto gate = stopping_distance(limits, std::max(point.plan_speed_mps, forward));
    if (!measured || !gate)
        return false;

    OtApproachReport out{.flags = OT_APPROACH_MONITORING,
                         .along_mps = point.along_mps,
                         .remaining_m = point.remaining_m,
                         .gate_m = gate->total_m + hover_capture_m,
                         .stopping_m = measured->total_m,
                         .margin_m = point.remaining_m - measured->total_m,
                         .reference_speed_mps = point.plan_speed_mps,
                         .measured_braking_mps2 = credit,
                         .motion_m = measured->motion_m};
    if (forward > point.plan_speed_mps + limits.speed_margin_mps)
        out.flags |= OT_APPROACH_FAST;
    if (out.margin_m < 0.)
        out.flags |= OT_APPROACH_RESERVE_USED;
    if (point.remaining_m < -3.)
        out.flags |= OT_APPROACH_OVERRUN;

    auto next = state;
    if (!state.active && (point.early_brake || point.remaining_m <= out.gate_m)) {
        next.active = 1;
        next.speed_mps = point.plan_speed_mps;
    }
    if (next.active) {
        out.flags |= OT_APPROACH_ACTIVE;
        // A newly admitted lane can have an older observation, while
        // its speed reference is from the most recent voter decision.
        const double reference_dt = point.published_reference ? sample_s : point.elapsed_s;
        if (state.active && point.pause_braking) {
            if (!release_braking(limits, reference_dt, next, out))
                return false;
        } else if (state.active) {
            const auto nominal = stopping_distance(limits, state.speed_mps, state.braking_mps2);
            if (!nominal)
                return false;
            // Deduct response distance and any excess measured stopping
            // demand once. A low measurement cannot justify a speed increase.
            const double excess = std::max(0., measured->total_m - nominal->total_m);
            const double room = point.remaining_m - hover_capture_m - nominal->response_m - excess;
            if (!shape_speed(limits, reference_dt, room, next, out))
                return false;
        }
        next.measured_braking_mps2 = credit;
        next.last_along_mps = point.along_mps;
        out.reference_speed_mps = next.speed_mps;
        out.braking_mps2 = next.braking_mps2;
        if (point.pause_braking && next.speed_mps > 0.) {
            out.flags |= OT_APPROACH_PAUSED;
            if (point.pause_by_peer)
                out.flags |= OT_APPROACH_PEER_PAUSE;
        }
        monitor_room(!state.active, point.elapsed_s, next, out);
    }
    if (!valid_approach_report(out) || std::abs(out.jerk_mps3) > limits.jerk_mps3 + 1.e-8)
        return false;
    state = next;
    report = out;
    return true;
}
} // namespace opentriplex
