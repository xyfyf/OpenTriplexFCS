// SPDX-License-Identifier: GPL-3.0-or-later
// 高度是沿程的函数。改变地速时，垂速和垂向加速度必须一起更新。
// Ground acceleration contributes h'(s) a even at the inflection point.
#include "VerticalPath.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double speed_limit = 80.;
constexpr double tangent_limit = 3.;
constexpr double climb_limit = 2.;
constexpr double vertical_limit = .5;
// Only round an excess at an analytic boundary, never a genuine overload.
constexpr double roundoff = 1.e-12;

bool geometry_ok(const OtLeg& leg) noexcept
{
    return (leg.path.kind == OT_LINE || leg.path.kind == OT_ORBIT) &&
           wing::ok(leg.length, 2., 320000.) && wing::ok(leg.initial_h, 2., 80.) &&
           wing::ok(leg.final_h, 2., 80.) && wing::ok(leg.climb_start, 0., leg.length) &&
           wing::ok(leg.climb_end, leg.climb_start + 1., leg.length);
}

void flag(VerticalPathReport& result, VerticalLimit reason) noexcept
{
    result.flags |= static_cast<unsigned>(reason);
}

void profile(VerticalPathReport& r) noexcept
{
    if (r.along_m <= r.start_m) {
        flag(r, VerticalLimit::InitialLevel);
        r.height_m = r.initial_height_m;
        return;
    }
    if (r.along_m >= r.end_m) {
        flag(r, VerticalLimit::FinalLevel);
        r.height_m = r.final_height_m;
        return;
    }
    const double length = r.end_m - r.start_m;
    const double delta = r.final_height_m - r.initial_height_m;
    // Evaluate from the nearer endpoint. The reflected quintic has the
    // same first derivative and the opposite second derivative.
    const double before = r.along_m - r.start_m, after = r.end_m - r.along_m;
    const double u = std::min(before, after) / length;
    const double fraction = u * u * u * (10. + u * (-15. + 6. * u));
    const double product = u * (1. - u);
    const double change = delta * fraction;
    r.height_m = before <= after ? r.initial_height_m + change : r.final_height_m - change;
    r.slope = delta * 30. * product * product / length;
    const double curvature = delta * 60. * product * (1. - 2. * u) / (length * length);
    r.curvature_per_m = before <= after ? curvature : -curvature;
}

// Intersection with |offset + factor * x| <= limit. Normalize the
// direction first so descending paths and negative curvature use the
// correct endpoints. An inactive or tiny coefficient needs no division.
struct Interval {
    double low, high;

    bool restrict_by(double offset, double factor, double limit) noexcept
    {
        if (factor < 0.) {
            factor = -factor;
            offset = -offset;
        }
        const double first = offset + factor * low, last = offset + factor * high;
        if (first > limit + roundoff || last < -limit - roundoff)
            return false;
        if (first < -limit - roundoff)
            low = std::clamp((-limit - offset) / factor, low, high);
        if (last > limit + roundoff)
            high = std::clamp((limit - offset) / factor, low, high);
        return true;
    }

    void include(double input) noexcept
    {
        low = std::min(low, input);
        high = std::max(high, input);
    }
};

double check(double value, double limit, VerticalPathReport& result, VerticalLimit reason) noexcept
{
    if (std::abs(value) <= limit + roundoff)
        return std::clamp(value, -limit, limit);
    flag(result, reason);
    return value;
}

void limits(VerticalPathReport& r) noexcept
{
    const double squared = r.speed_mps * r.speed_mps;
    const double bend = r.curvature_per_m * squared;
    const double ramp = r.slope * r.acceleration_mps2;
    r.climb_mps = check(r.slope * r.speed_mps, climb_limit, r, VerticalLimit::ClimbRate);
    r.climb_accel_mps2 = check(bend + ramp, vertical_limit, r, VerticalLimit::Acceleration);
    const bool accepted = r.within_limits();

    // First intersect the climb constraint in v, then solve the
    // acceleration constraint in v². The speed is nonnegative, so both
    // bounds map back monotonically. The lower bound can be nonzero.
    Interval speed{0., speed_limit};
    static_cast<void>(speed.restrict_by(0., r.slope, climb_limit)); // v = 0 always fits
    Interval square{0., speed.high * speed.high};
    if (square.restrict_by(ramp, r.curvature_per_m, vertical_limit)) {
        speed = {std::sqrt(square.low), std::sqrt(square.high)};
        if (accepted)
            speed.include(r.speed_mps);
        r.min_speed_mps = speed.low;
        r.max_speed_mps = speed.high;
    } else {
        flag(r, VerticalLimit::NoSpeedInterval);
        r.min_speed_mps = speed_limit;
        r.max_speed_mps = 0.;
    }

    // At fixed v, the climb rate is independent of tangential
    // acceleration. No choice of a can repair a violated rate limit.
    Interval acceleration{-tangent_limit, tangent_limit};
    if (!r.has(VerticalLimit::ClimbRate) &&
        acceleration.restrict_by(bend, r.slope, vertical_limit)) {
        if (accepted)
            acceleration.include(r.acceleration_mps2);
        r.min_accel_mps2 = acceleration.low;
        r.max_accel_mps2 = acceleration.high;
    } else {
        flag(r, VerticalLimit::NoAccelerationInterval);
        r.min_accel_mps2 = tangent_limit;
        r.max_accel_mps2 = -tangent_limit;
    }
}
} // namespace

bool vertical_path(const OtLeg& leg, double along, double speed, double acceleration,
                   VerticalPathReport& out) noexcept
{
    if (!geometry_ok(leg) || !wing::bounded(along, 320000.) || !wing::ok(speed, 0., speed_limit) ||
        !wing::bounded(acceleration, tangent_limit))
        return false;
    VerticalPathReport result{.flags = static_cast<unsigned>(VerticalLimit::Active),
                              .initial_height_m = leg.initial_h,
                              .final_height_m = leg.final_h,
                              .start_m = leg.climb_start,
                              .end_m = leg.climb_end,
                              .along_m = along,
                              .speed_mps = speed,
                              .acceleration_mps2 = acceleration};
    profile(result);
    limits(result);
    out = result;
    return true;
}

bool valid_vertical_path_report(const VerticalPathReport& report) noexcept
{
    if (!report.flags)
        return report == VerticalPathReport{};
    // Radius and course do not enter a height law parameterized by arc
    // length. Replay just the spatial profile, including both tangencies.
    const OtLeg leg{.path = {.kind = OT_LINE},
                    .length = std::max(2., report.end_m),
                    .initial_h = report.initial_height_m,
                    .final_h = report.final_height_m,
                    .climb_start = report.start_m,
                    .climb_end = report.end_m};
    VerticalPathReport expected{};
    return vertical_path(leg, report.along_m, report.speed_mps, report.acceleration_mps2,
                         expected) &&
           report == expected;
}

double vertical_speed_ceiling(const OtLeg& leg, double max_abs_accel) noexcept
{
    if (!geometry_ok(leg) || !wing::ok(max_abs_accel, 0., tangent_limit))
        return -1.;
    const double length = leg.climb_end - leg.climb_start;
    const double delta = std::abs(leg.final_h - leg.initial_h);
    // Combine the plan's separate extrema conservatively. At every s,
    // |h'' v² + h' a| <= max|h''| v² + max|h'| max|a|.
    const double slope = wing::height_slope_peak * delta / length;
    const double curvature = wing::height_accel_bound * delta / (length * length);
    const double room = vertical_limit - slope * max_abs_accel;
    if (room <= 0.)
        return 0.;
    double ceiling = speed_limit;
    if (slope * ceiling > climb_limit)
        ceiling = climb_limit / slope;
    if (curvature * ceiling * ceiling > room)
        ceiling = std::sqrt(room / curvature);
    return ceiling;
}
} // namespace opentriplex
