// SPDX-License-Identifier: GPL-3.0-or-later
#include "LocalProjection.hpp"
#include <cmath>
#include <limits>
#include <numbers>

namespace opentriplex
{
namespace
{
constexpr std::int64_t half_turn = 1800000000LL;
constexpr std::int64_t quarter_turn = half_turn / 2;

// The difference of two valid signed E7 longitudes can overflow int32_t.
// A longitude printed as either -180 or +180 describes the same meridian.
std::int64_t wrap_longitude(std::int64_t value) noexcept
{
    if (value >= half_turn)
        return value - 2 * half_turn;
    if (value < -half_turn)
        return value + 2 * half_turn;
    return value;
}

bool geodetic_range(std::int64_t lat, std::int64_t lon) noexcept
{
    return lat >= -quarter_turn && lat <= quarter_turn && lon >= -half_turn && lon <= half_turn;
}
} // namespace

bool LocalProjection::valid(const NavOrigin& origin) noexcept
{
    if (!geodetic_range(origin.lat0, origin.lon0) ||
        !(origin.cos_lat >= .1f && origin.cos_lat <= 1.f))
        return false;
    const double latitude = double(origin.lat0) * (std::numbers::pi / double(half_turn));
    return std::abs(double(origin.cos_lat) - std::cos(latitude)) <= 1.e-6;
}

bool LocalProjection::same_frame(const NavOrigin& first, const NavOrigin& second) noexcept
{
    // Barometric and magnetic calibration are observations. The coordinate
    // origin, projection scale and vertical datum must be identical.
    return valid(first) && valid(second) && first.lat0 == second.lat0 &&
           wrap_longitude(std::int64_t(first.lon0) - second.lon0) == 0 &&
           first.alt0_mm == second.alt0_mm && first.cos_lat == second.cos_lat;
}

bool LocalProjection::contains(const LocalPoint& p) noexcept
{
    return std::abs(p.north_m) <= position_limit_m && std::abs(p.east_m) <= position_limit_m &&
           std::abs(p.down_m) <= position_limit_m;
}

bool LocalProjection::project(const NavOrigin& origin, const GeodeticPoint& fix,
                              LocalPoint& position) noexcept
{
    if (!valid(origin) || !geodetic_range(fix.latitude_e7, fix.longitude_e7))
        return false;
    const auto n = std::int64_t(fix.latitude_e7) - origin.lat0;
    const auto e = wrap_longitude(std::int64_t(fix.longitude_e7) - origin.lon0);
    const auto d = std::int64_t(origin.alt0_mm) - fix.altitude_msl_mm;
    const LocalPoint candidate{double(n) * metres_per_e7,
                               double(e) * metres_per_e7 * origin.cos_lat, double(d) * .001};
    // Limit metres rather than longitude ticks. Meridians converge toward
    // the poles, so the same E7 difference does not imply the same range.
    if (std::abs(candidate.north_m) > observation_limit_m ||
        std::abs(candidate.east_m) > observation_limit_m ||
        std::abs(candidate.down_m) > position_limit_m)
        return false;
    position = candidate;
    return true;
}

bool LocalProjection::unproject(const NavOrigin& origin, const LocalPoint& position,
                                GeodeticPoint& fix) noexcept
{
    if (!valid(origin) || !contains(position))
        return false;
    const auto lat = std::int64_t(origin.lat0) + std::llround(position.north_m / metres_per_e7);
    const auto lon =
        wrap_longitude(std::int64_t(origin.lon0) +
                       std::llround(position.east_m / (metres_per_e7 * origin.cos_lat)));
    const auto msl = std::int64_t(origin.alt0_mm) - std::llround(position.down_m * 1000.);
    if (!geodetic_range(lat, lon) || msl < std::numeric_limits<std::int32_t>::min() ||
        msl > std::numeric_limits<std::int32_t>::max())
        return false;
    fix = {static_cast<std::int32_t>(lat), static_cast<std::int32_t>(lon),
           static_cast<std::int32_t>(msl)};
    return true;
}
} // namespace opentriplex
