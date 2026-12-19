// SPDX-License-Identifier: GPL-3.0-or-later
// 求解能同时满足空速和偏流角限制的地速区间。
// Only the forward branch of the wind triangle is admissible.
#include "WindTriangle.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace opentriplex
{
namespace
{
constexpr double pi = std::numbers::pi;
constexpr double roundoff_mps = 1.e-12;

bool between(double value, double low, double high) noexcept
{
    return value >= low && value <= high;
}

bool valid(const WindRequest& x) noexcept
{
    return between(x.bearing_rad, -pi, pi) && between(x.wind_north_mps, -30., 30.) &&
           between(x.wind_east_mps, -30., 30.) && between(x.wind_down_mps, -30., 30.) &&
           between(x.climb_mps, -4., 4.) && between(x.ground_mps, 0., 80.) &&
           between(x.min_ground_mps, 0., x.max_ground_mps) && x.max_ground_mps <= 80. &&
           between(x.min_tas_mps, 0., 150.) && x.max_tas_mps > 0. && x.max_tas_mps <= 77. &&
           between(x.max_crab_rad, 0., .34) && between(x.min_forward_mps, 5., 80.);
}

void flag(WindSolution& y, WindLimit limit) noexcept
{
    y.flags |= static_cast<unsigned>(limit);
}

WindSolution unreachable(WindSolution y) noexcept
{
    y.status = WindStatus::Unreachable;
    flag(y, WindLimit::NoSpeedInterval);
    return y;
}

// In track coordinates the horizontal air vector is (Vg - along, -cross).
// The relative climb is fixed, so only the first component varies with Vg.
void project(const WindRequest& x, WindSolution& y) noexcept
{
    const double c = std::cos(x.bearing_rad), s = std::sin(x.bearing_rad);
    y.along_mps = x.wind_north_mps * c + x.wind_east_mps * s;
    y.cross_mps = x.wind_east_mps * c - x.wind_north_mps * s;
    // An axis-aligned wind must still permit a zero-crab request at +/-pi.
    if (std::abs(y.cross_mps) <= roundoff_mps)
        y.cross_mps = 0.;
    y.vertical_mps = x.climb_mps + x.wind_down_mps;
}

void check_request(const WindRequest& x, double transverse, double tangent,
                   WindSolution& y) noexcept
{
    const double forward = x.ground_mps - y.along_mps;
    y.requested_tas_mps = std::hypot(forward, transverse);
    if (x.ground_mps < x.min_ground_mps)
        flag(y, WindLimit::LowGround);
    if (x.ground_mps > x.max_ground_mps)
        flag(y, WindLimit::HighGround);
    if (forward + roundoff_mps < x.min_forward_mps)
        flag(y, WindLimit::Forward);
    if (std::abs(y.cross_mps) > (std::max(0., forward) + roundoff_mps) * tangent)
        flag(y, WindLimit::Drift);
    if (y.requested_tas_mps + roundoff_mps < x.min_tas_mps)
        flag(y, WindLimit::LowAirspeed);
    if (y.requested_tas_mps > x.max_tas_mps + roundoff_mps)
        flag(y, WindLimit::HighAirspeed);
}

double axial_bound(double tas, double transverse) noexcept
{
    // TAS^2 = forward^2 + transverse^2. A floor below transverse imposes
    // no further restriction. The ceiling is checked before inversion.
    return std::sqrt(std::max(0., tas - transverse) * (tas + transverse));
}
} // namespace

WindSolution solve_wind_triangle(const WindRequest& x) noexcept
{
    if (!valid(x))
        return {};

    WindSolution y{};
    project(x, y);
    const double transverse = std::hypot(y.cross_mps, y.vertical_mps);
    const double tangent = std::tan(x.max_crab_rad);
    check_request(x, transverse, tangent, y);

    // The crab constraint is |cross| <= forward * tan(max_crab).
    // Test the best available forward speed first. This also handles a
    // zero or extremely narrow heading allowance without dividing by zero.
    const double available = x.max_ground_mps - y.along_mps;
    const double cross = std::abs(y.cross_mps);
    if (available + roundoff_mps < x.min_forward_mps ||
        cross > (available + roundoff_mps) * tangent || transverse >= x.max_tas_mps ||
        x.min_tas_mps > x.max_tas_mps)
        return unreachable(y);

    const double drift = cross > 0. ? cross / tangent : 0.;
    const double minimum =
        std::max({x.min_forward_mps, drift, axial_bound(x.min_tas_mps, transverse)});
    const double maximum = axial_bound(x.max_tas_mps, transverse);
    double low = std::max(x.min_ground_mps, y.along_mps + minimum);
    double high = std::min(x.max_ground_mps, y.along_mps + maximum);
    if (low > high + roundoff_mps)
        return unreachable(y);

    // Preserve a singleton interval when two analytic bounds coincide.
    // The direct TAS check avoids nudging a speed already on the boundary.
    if (low > high)
        low = high = std::clamp(.5 * (low + high), x.min_ground_mps, x.max_ground_mps);
    if (!y.flags) {
        low = std::min(low, x.ground_mps);
        high = std::max(high, x.ground_mps);
    }
    y.min_ground_mps = low;
    y.max_ground_mps = high;
    y.ground_mps = std::clamp(x.ground_mps, low, high);
    const double forward = y.ground_mps - y.along_mps;
    y.horizontal_air_mps = std::hypot(forward, y.cross_mps);
    y.tas_mps = std::hypot(forward, transverse);
    y.crab_rad = std::clamp(std::atan2(-y.cross_mps, forward), -x.max_crab_rad, x.max_crab_rad);
    y.heading_rad = std::remainder(x.bearing_rad + y.crab_rad, 2. * pi);
    y.status = y.flags ? WindStatus::Adjusted : WindStatus::Exact;
    return y;
}
} // namespace opentriplex
