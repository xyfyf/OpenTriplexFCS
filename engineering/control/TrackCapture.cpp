// SPDX-License-Identifier: GPL-3.0-or-later
// 在航迹法向上评估响应延迟与最小制漂距离。
// No trajectory integration or path sampling. Right-of-track is positive.
#include "TrackCapture.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool valid(const TrackCaptureInput& x) noexcept
{
    // The ground vector may have two components of 120 m/s before
    // projection. A zero lateral budget is valid and must be reported.
    return std::abs(x.error_m) <= 150000. && std::abs(x.along_mps) <= 170. &&
           std::abs(x.across_mps) <= 170. && std::abs(x.curvature_per_m) <= .02 &&
           x.lateral_limit_mps2 >= 0. && x.lateral_limit_mps2 <= 5. && x.half_width_m >= 1. &&
           x.half_width_m <= 5000. && x.response_s >= 0. && x.response_s <= 10.;
}

void flag(TrackCaptureReport& y, CaptureLimit reason) noexcept
{
    y.flags |= static_cast<unsigned>(reason);
}

double closing_edge(const TrackCaptureInput& x, double turn) noexcept
{
    // Even a returning track can overshoot the opposite boundary.
    // With no drift assess correction towards the centreline. At the
    // centre compare against the side with less residual authority.
    if (x.across_mps != 0.)
        return std::copysign(1., x.across_mps);
    if (x.error_m != 0.)
        return std::copysign(1., x.error_m);
    return turn > 0. ? -1. : 1.;
}

double closing_speed_limit(double distance, double acceleration, double delay) noexcept
{
    // Solve v*delay + v^2/(2*a) <= distance. Rationalizing the positive
    // root prevents cancellation when very little room remains.
    const double square = 2. * acceleration * std::max(0., distance);
    if (square == 0.)
        return 0.;
    const double lost_speed = acceleration * delay;
    return square / (std::sqrt(lost_speed * lost_speed + square) + lost_speed);
}

double bounded_requirement(double energy, double divisor, double cap,
                           TrackCaptureReport& y) noexcept
{
    // Called only for nonzero drift. No positive acceleration, or no
    // distance left for braking, makes the corresponding demand unbounded.
    if (divisor <= 0. || energy > cap * divisor) {
        flag(y, CaptureLimit::Capped);
        return cap;
    }
    return energy / divisor;
}

void assess_drift(const TrackCaptureInput& x, TrackCaptureReport& y) noexcept
{
    const double speed = std::abs(x.across_mps);
    const double room = x.half_width_m - y.edge_sign * x.error_m;
    const double remaining = room - speed * x.response_s;
    y.max_closing_mps = closing_speed_limit(room, y.available_mps2, x.response_s);
    y.response_m = speed * x.response_s;
    if (speed > 0.) {
        if (y.edge_sign * x.error_m >= 0.)
            y.outward_mps = speed;
        if (remaining <= 0.)
            flag(y, CaptureLimit::Response);

        // The inequality is checked with uncapped quantities. Display
        // clipping cannot turn an infeasible case into a positive margin.
        const double energy = .5 * speed * speed;
        if (remaining <= 0. || y.available_mps2 <= 0. || energy > y.available_mps2 * remaining)
            flag(y, CaptureLimit::InsufficientRoom);
        y.stopping_m = bounded_requirement(energy, y.available_mps2, capture_distance_cap_m, y);
        y.required_mps2 = bounded_requirement(energy, remaining, capture_accel_cap_mps2, y);
    }
    y.margin_m = remaining - y.stopping_m;
    y.correction_mps2 = -y.edge_sign * y.required_mps2;
    y.lateral_mps2 =
        std::clamp(y.turn_mps2 + y.correction_mps2, -x.lateral_limit_mps2, x.lateral_limit_mps2);
}
} // namespace

TrackCaptureReport assess_track_capture(const TrackCaptureInput& x) noexcept
{
    TrackCaptureReport y{};
    if (!valid(x))
        return y;

    // At offset e, the tangent rotates by k*V_along/(1-k*e).
    // The actual normal acceleration needed to keep that offset is
    // V_along times this angular rate. Reject an orbit projection at
    // or through its centre, including the 1 m singularity guard in track.cpp.
    const double scale = 1. - x.curvature_per_m * x.error_m;
    if (scale < std::abs(x.curvature_per_m)) {
        flag(y, CaptureLimit::SingularGeometry);
        return y;
    }
    y.turn_mps2 = x.along_mps * x.along_mps * x.curvature_per_m / scale;
    y.edge_sign = closing_edge(x, y.turn_mps2);

    // e'' = lateral - turn. On the right edge, full left acceleration
    // can reverse outward drift at A + turn. On the left, it is A - turn.
    // Subtracting |turn| on both sides would erase this asymmetry.
    y.available_mps2 = std::max(0., x.lateral_limit_mps2 + y.edge_sign * y.turn_mps2);
    if (std::abs(x.error_m) > x.half_width_m)
        flag(y, CaptureLimit::Outside);
    if (x.along_mps <= 0.)
        flag(y, CaptureLimit::NonForward);
    if (std::abs(y.turn_mps2) > x.lateral_limit_mps2)
        flag(y, CaptureLimit::TurnLimit);
    if (y.available_mps2 == 0. || x.lateral_limit_mps2 == 0.)
        flag(y, CaptureLimit::NoAuthority);

    assess_drift(x, y);
    if (y.flags)
        y.status = CaptureStatus::Restricted;
    else if (x.across_mps == 0.)
        y.status = CaptureStatus::Clear;
    else
        y.status = y.outward_mps > 0. ? CaptureStatus::Correcting : CaptureStatus::Recovering;
    return y;
}
} // namespace opentriplex
