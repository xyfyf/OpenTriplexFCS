// SPDX-License-Identifier: GPL-3.0-or-later
// 同一套执行器同时满足三轴需求，不把三个单轴极值拼成一条指令。
#include "CombinedMoments.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr double force_tolerance_n = 1.e-8;
constexpr double moment_tolerance_nm = 1.e-6;

bool valid_floor(const MomentVector& floor) noexcept
{
    for (double magnitude : floor)
        if (!(magnitude >= .01 && magnitude <= 1.e5))
            return false;
    return true;
}

// Independent of the interpolation weights. Rebuild all four physical
// rows after removing roundoff at a travel stop.
bool realizes(const F11Problem& p, const EffectorValues& x, const StationValues& up,
              double minimum_up_n, const MomentVector& desired, const EffectorValues& y) noexcept
{
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        const bool motor = j < F11_STATIONS;
        if (!(p.lo[j] >= (motor ? 0. : -.6) && p.hi[j] <= (motor ? 7000. : .6) && p.lo[j] <= x[j] &&
              x[j] <= p.hi[j] && p.lo[j] <= y[j] && y[j] <= p.hi[j] &&
              p.b[0][j] == (motor ? 1. : 0.)))
            return false;
        if (motor && !(std::abs(up[j]) <= 1.))
            return false;
        for (unsigned i = 1; i < 4; ++i)
            if (!(std::abs(p.b[i][j]) <= (motor ? 10. : 3.e5)))
                return false;
    }
    const auto meets_support = [&](const EffectorValues& value) {
        return std::inner_product(up.begin(), up.end(), value.begin(), 0.) + force_tolerance_n >=
               minimum_up_n;
    };
    if (!(minimum_up_n >= 0.) || !meets_support(x) || !meets_support(y))
        return false;
    for (unsigned i = 0; i < 4; ++i) {
        double delta = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            delta += p.b[i][j] * (y[j] - x[j]);
        if (!(std::abs(delta - (i == 0 ? 0. : desired[i - 1])) <=
              (i == 0 ? force_tolerance_n : moment_tolerance_nm)))
            return false;
    }
    return true;
}

bool consistent(const CombinedMoments& capability, const MomentVector& floor) noexcept
{
    const auto& r = capability.report;
    if (r.active != 1u || !valid_floor(floor))
        return false;
    unsigned mask = 0u;
    const double largest = *std::max_element(floor.begin(), floor.end());
    double minimum = std::numeric_limits<double>::infinity();
    for (unsigned corner = 0; corner < 8u; ++corner) {
        const auto& ray = capability.corners[corner];
        if (!(ray.scale == r.scale[corner] && ray.scale >= 0. && ray.upper_scale >= ray.scale &&
              std::isfinite(ray.upper_scale) && ray.pivots <= 96u &&
              (ray.upper_scale - ray.scale) * largest <=
                  moment_tolerance_nm +
                      4. * std::numeric_limits<double>::epsilon() * largest * ray.upper_scale))
            return false;
        minimum = std::min(minimum, ray.scale);
        if (ray.scale < 1.)
            mask |= 1u << corner;
    }
    return minimum == r.minimum_scale && mask == r.short_corners;
}

bool verified_corners(const F11Problem& p, const EffectorValues& x, const StationValues& up,
                      double minimum_up_n, const CombinedMoments& capability,
                      const MomentVector& floor) noexcept
{
    if (!consistent(capability, floor))
        return false;
    // The whole box is a claim about this allocation. A zero weight in
    // this particular interpolation cannot exempt a corrupted corner.
    for (unsigned i = 0; i < capability.corners.size(); ++i) {
        const auto& ray = capability.corners[i];
        auto target = signed_corner(floor, i);
        for (double& value : target)
            value *= ray.scale;
        if (!realizes(p, x, up, minimum_up_n, target, ray.command))
            return false;
    }
    return true;
}
} // namespace

MomentVector signed_corner(const MomentVector& floor, unsigned index) noexcept
{
    MomentVector result{};
    for (unsigned i = 0; i < 3u; ++i)
        result[i] = index & (1u << i) ? floor[i] : -floor[i];
    return result;
}

std::optional<CombinedMoments> combined_moments(const F11Problem& p, const EffectorValues& x,
                                                const StationValues& up, double minimum_up_n,
                                                const MomentVector& floor) noexcept
{
    if (!valid_floor(floor))
        return std::nullopt;
    CombinedMoments result{};
    auto& report = result.report;
    report.active = 1u;
    std::copy(floor.begin(), floor.end(), report.floor_nm);
    report.minimum_scale = std::numeric_limits<double>::infinity();
    // A convex set contains a box iff it contains each vertex. The six
    // independent scalar extrema alone cannot establish this property.
    for (unsigned corner = 0; corner < 8u; ++corner) {
        const auto demand = signed_corner(floor, corner);
        const auto ray = moment_ray(p, x, up, minimum_up_n, demand);
        if (!ray)
            return std::nullopt;
        result.corners[corner] = *ray;
        report.scale[corner] = ray->scale;
        report.minimum_scale = std::min(report.minimum_scale, ray->scale);
        if (ray->scale < 1.)
            report.short_corners |= 1u << corner;
    }
    if (!verified_corners(p, x, up, minimum_up_n, result, floor))
        return std::nullopt;
    return result;
}

std::optional<EffectorValues> mix_moments(const F11Problem& p, const EffectorValues& x,
                                          const StationValues& up, double minimum_up_n,
                                          const CombinedMoments& capability,
                                          const MomentVector& change) noexcept
{
    const auto& r = capability.report;
    const MomentVector floor{r.floor_nm[0], r.floor_nm[1], r.floor_nm[2]};
    if (!verified_corners(p, x, up, minimum_up_n, capability, floor))
        return std::nullopt;
    double scale = 0.;
    for (unsigned axis = 0; axis < 3u; ++axis) {
        const double magnitude = std::abs(change[axis]);
        if (!(magnitude <= r.minimum_scale * floor[axis]) || !std::isfinite(magnitude))
            return std::nullopt;
        scale = std::max(scale, magnitude / floor[axis]);
    }
    if (scale == 0.)
        return realizes(p, x, up, minimum_up_n, change, x) ? std::optional{x} : std::nullopt;

    // Shrink each extremal solution towards the known allocation, then
    // interpolate on the three coordinates of a box through this request.
    // Choosing the smallest such box avoids spending authority at zero.
    scale = std::min(scale, r.minimum_scale);
    MomentVector positive{};
    for (unsigned axis = 0; axis < 3u; ++axis) {
        const double radius = scale * floor[axis];
        if (!(radius > 0.))
            return std::nullopt;
        positive[axis] = std::clamp(.5 * (1. + change[axis] / radius), 0., 1.);
    }

    EffectorValues delta{};
    for (unsigned corner = 0; corner < 8u; ++corner) {
        const auto& ray = capability.corners[corner];
        double weight = scale / ray.scale;
        for (unsigned axis = 0; axis < 3u; ++axis)
            weight *= (corner & (1u << axis)) ? positive[axis] : 1. - positive[axis];
        if (weight == 0.)
            continue;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            delta[j] += weight * (ray.command[j] - x[j]);
    }
    EffectorValues y{};
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        const double raw = x[j] + delta[j];
        const double tolerance = j < F11_STATIONS ? force_tolerance_n : 1.e-11;
        if (!(p.lo[j] <= p.hi[j] && p.lo[j] - tolerance <= raw && raw <= p.hi[j] + tolerance))
            return std::nullopt;
        y[j] = std::clamp(raw, p.lo[j], p.hi[j]);
    }
    if (!realizes(p, x, up, minimum_up_n, change, y))
        return std::nullopt;
    return y;
}
} // namespace opentriplex
