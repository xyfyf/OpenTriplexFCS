// SPDX-License-Identifier: GPL-3.0-or-later
// 航迹边界保护 / A one-sided acceleration constraint on top of LNAV.
#include "CorridorProtection.hpp"
#include "TrackCapture.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace wing
{
namespace
{
using opentriplex::CaptureStatus;
using opentriplex::TrackCaptureInput;
using opentriplex::TrackCaptureReport;
constexpr unsigned release_samples = 40u;
constexpr unsigned restriction_count_limit = 200u;
constexpr double entry_fraction = .80;
constexpr double exit_fraction = .60;
constexpr double buffered_fraction = .90;

bool valid_line_or_arc(const OtPath& path) noexcept
{
    return bounded(path.north, 50000.) && bounded(path.east, 50000.) && bounded(path.course, pi) &&
           path.curvature == 0. &&
           ((path.kind == OT_LINE && path.radius == 0.) ||
            (path.kind == OT_ORBIT && ok(std::abs(path.radius), 50., 50000.)));
}

bool same_path(const OtPath& a, const OtPath& b) noexcept
{
    return a.kind == b.kind && a.north == b.north && a.east == b.east && a.course == b.course &&
           a.radius == b.radius && a.curvature == b.curvature;
}

TrackCaptureInput projection(const OtCorridorReport& report, double authority) noexcept
{
    return {.error_m = report.error_m,
            .along_mps = report.along_mps,
            .across_mps = report.across_mps,
            .curvature_per_m = report.curvature_per_m,
            .lateral_limit_mps2 = authority,
            .half_width_m = report.limits.half_width_m,
            .response_s = report.limits.response_s};
}

bool threatened(const TrackCaptureInput& in, const TrackCaptureReport& reach) noexcept
{
    return reach.restricted() || reach.margin_m <= (1. - entry_fraction) * in.half_width_m ||
           std::abs(in.error_m) >= entry_fraction * in.half_width_m;
}

bool recovered(const TrackCaptureInput& in, const TrackCaptureReport& reach) noexcept
{
    return !reach.restricted() && reach.margin_m >= (1. - exit_fraction) * in.half_width_m &&
           std::abs(in.error_m) <= exit_fraction * in.half_width_m;
}

void monitor(OtCorridorHistory& next, const TrackCaptureInput& in,
             const TrackCaptureReport& reach) noexcept
{
    next.restricted_samples =
        reach.restricted() ? increment(next.restricted_samples, restriction_count_limit) : 0u;
    if (threatened(in, reach)) {
        next.held = 1u;
        next.clear_samples = 0u;
    } else if (next.held) {
        next.clear_samples = recovered(in, reach) ? next.clear_samples + 1u : 0u;
        if (next.clear_samples == release_samples)
            next = {};
    }
}

// Preserve an already stronger correction. Reserve the last ten percent
// of the width while the guard is active. Turn acceleration is already
// included in the computed boundary and must not be added a second time.
double constrain(const TrackCaptureInput& input, const TrackCaptureReport& reach, bool held,
                 double nominal, double& boundary) noexcept
{
    boundary = nominal;
    if (!held || input.along_mps <= 0. || input.lateral_limit_mps2 == 0.)
        return nominal;
    const double width = input.half_width_m;
    const double offset = std::abs(input.error_m);
    const double near_side = std::copysign(1., input.error_m);
    const double inward = -near_side * input.across_mps;
    const bool far_risk = inward > 0. && reach.margin_m <= (1. - entry_fraction) * width;
    const bool near_edge = offset >= entry_fraction * width;
    auto buffered = input;
    buffered.half_width_m *= buffered_fraction;
    const auto correction = opentriplex::assess_track_capture(buffered);
    double side = reach.edge_sign;
    if (near_edge && !far_risk) {
        // Blend continuously across zero drift. A small change of sign
        // cannot restore a full outward turn on a selected heading.
        side = near_side;
        const double strength = ramp(offset, entry_fraction * width, buffered.half_width_m);
        const double hard = -side * input.lateral_limit_mps2;
        const double trim =
            clamp(reach.turn_mps2, -input.lateral_limit_mps2, input.lateral_limit_mps2);
        boundary = mix(mix(trim, hard, strength), nominal, ramp(inward, 0., 1.));
        if (inward < 0.)
            boundary = side > 0. ? std::min(boundary, correction.lateral_mps2)
                                 : std::max(boundary, correction.lateral_mps2);
    } else if (far_risk || reach.outward_mps > 0.) {
        boundary = correction.lateral_mps2;
    } else
        return nominal;
    boundary = clamp(boundary, -input.lateral_limit_mps2, input.lateral_limit_mps2);
    return side > 0. ? std::min(nominal, boundary) : std::max(nominal, boundary);
}

bool inactive(const OtCorridorReport& r) noexcept
{
    return !r.history.held && !r.history.clear_samples && !r.history.restricted_samples &&
           !r.reasons && !r.corrected && r.limits.half_width_m == 0. && r.limits.response_s == 0. &&
           r.course_rad == 0. && r.error_m == 0. && r.along_mps == 0. && r.across_mps == 0. &&
           r.curvature_per_m == 0. && r.turn_mps2 == 0. && r.available_mps2 == 0. &&
           r.stopping_m == 0. && r.margin_m == 0. && r.max_closing_mps == 0. &&
           r.original_mps2 == 0. && r.boundary_mps2 == 0. && r.command_mps2 == 0.;
}
} // namespace

bool valid_corridor_limits(const OtCorridorLimits& limits) noexcept
{
    if (limits.half_width_m == 0.)
        return limits.response_s == 0.;
    return ok(limits.half_width_m, 5., 100.) && ok(limits.response_s, 0., 5.);
}

bool valid_corridor_request(const OtFlightRequest& r) noexcept
{
    if (!valid_corridor_limits(r.corridor))
        return false;
    if (r.corridor.half_width_m == 0.)
        return same_path(r.corridor_path, {});
    if (r.intent != OT_CRUISE || !valid_line_or_arc(r.corridor_path))
        return false;
    // Only a selected course may substitute a tangent for a route line.
    return same_path(r.path, r.corridor_path) ||
           (r.path.kind == OT_TANGENT && r.path.curvature == 0. && r.corridor_path.kind == OT_LINE);
}

bool valid_corridor_history(const OtCorridorHistory& h) noexcept
{
    return h.held <= 1u && h.clear_samples < release_samples &&
           h.restricted_samples <= restriction_count_limit &&
           !(h.clear_samples && h.restricted_samples) &&
           (h.held || (!h.clear_samples && !h.restricted_samples));
}

bool valid_corridor_report(const OtCorridorReport& r, double authority, double command) noexcept
{
    if (!r.active)
        return inactive(r);
    if (r.active != 1u || !valid_corridor_limits(r.limits) || !valid_corridor_history(r.history) ||
        !bounded(r.course_rad, pi) || !bounded(r.original_mps2, authority) ||
        !bounded(r.boundary_mps2, authority) || !bounded(command, authority))
        return false;
    const auto input = projection(r, authority);
    const auto reach = opentriplex::assess_track_capture(input);
    if (reach.status == CaptureStatus::Invalid || r.reasons != reach.flags ||
        r.turn_mps2 != reach.turn_mps2 || r.available_mps2 != reach.available_mps2 ||
        r.stopping_m != reach.stopping_m || r.margin_m != reach.margin_m ||
        r.max_closing_mps != reach.max_closing_mps ||
        (threatened(input, reach) && !r.history.held) ||
        bool(r.history.restricted_samples) != reach.restricted() ||
        bool(r.history.clear_samples) != (r.history.held && recovered(input, reach)))
        return false;
    double boundary{};
    const double allowed = constrain(input, reach, r.history.held, r.original_mps2, boundary);
    return command == allowed && r.command_mps2 == command && r.boundary_mps2 == boundary &&
           r.corrected == static_cast<unsigned>(command != r.original_mps2);
}

bool corridor_flags_match(const OtCorridorReport& r, unsigned flags) noexcept
{
    return bool(flags & OT_CORRIDOR_HELD) == bool(r.history.held) &&
           bool(flags & OT_CORRIDOR_CORRECTION) == bool(r.corrected) &&
           bool(flags & OT_CORRIDOR_RESTRICTED) == bool(r.reasons);
}

bool protect_corridor(OtCorridorHistory& history, const OtWingInput& x, OtWingCommand& y) noexcept
{
    if (!valid_corridor_history(history) || !valid_corridor_request(x.request))
        return false;
    if (x.request.corridor.half_width_m == 0. || y.mode != OT_WING || y.lateral_blend < .90) {
        history = {};
        y.corridor = {};
        return true;
    }

    OtTrack reference = y.track;
    if (x.request.path.kind == OT_TANGENT &&
        !ot_track(&x.request.corridor_path, &x.track, &reference))
        return false;
    OtCorridorReport result{.history = history,
                            .active = 1u,
                            .limits = x.request.corridor,
                            .course_rad = reference.course,
                            .error_m = reference.error,
                            .along_mps = reference.along,
                            .across_mps = reference.across,
                            .curvature_per_m = reference.curvature,
                            .original_mps2 = y.track.lateral};
    const auto input = projection(result, y.lateral_limit);
    const auto reach = opentriplex::assess_track_capture(input);
    if (reach.status == CaptureStatus::Invalid)
        return false;
    monitor(result.history, input, reach);
    result.reasons = reach.flags;
    result.turn_mps2 = reach.turn_mps2;
    result.available_mps2 = reach.available_mps2;
    result.stopping_m = reach.stopping_m;
    result.margin_m = reach.margin_m;
    result.max_closing_mps = reach.max_closing_mps;
    result.command_mps2 =
        constrain(input, reach, result.history.held, result.original_mps2, result.boundary_mps2);
    result.corrected = result.original_mps2 != result.command_mps2;
    if (!valid_corridor_report(result, y.lateral_limit, result.command_mps2))
        return false;
    if (result.history.held)
        y.flags |= OT_CORRIDOR_HELD;
    if (result.reasons)
        y.flags |= OT_CORRIDOR_RESTRICTED;
    if (result.corrected) {
        y.flags |= OT_CORRIDOR_CORRECTION;
        y.track.lateral = result.command_mps2;
        y.track.yaw_rate = coordinated_yaw_rate(x.track, y.track.lateral);
    }
    y.corridor = result;
    history = result.history;
    return true;
}
} // namespace wing
