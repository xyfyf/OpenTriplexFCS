// SPDX-License-Identifier: GPL-3.0-or-later
// Six motors, one differential roll pair and one pitch/yaw pair.
#include "SurfaceReserve.hpp"
#include "SurfacePolytope.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
using balance::Band;
using balance::Region;
using balance::variables;
constexpr unsigned left = 6u, right = 7u, tail_a = 8u, tail_b = 9u;
constexpr unsigned last_motor = F11_STATIONS - 1u;
constexpr double force_roundoff = 1.e-8;

bool valid(const F11Problem& p, const EffectorValues& x, const StationValues& up) noexcept
{
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        const bool motor = j < F11_STATIONS;
        if (!(p.lo[j] >= (motor ? 0. : -.6) && p.hi[j] <= (motor ? 7000. : .6) && x[j] >= p.lo[j] &&
              x[j] <= p.hi[j] && p.b[0][j] == (motor ? 1. : 0.)))
            return false;
        if (motor) {
            if (!(std::abs(up[j]) <= 1.))
                return false;
            for (unsigned k = 1; k <= 3; ++k)
                if (!(std::abs(p.b[k][j]) <= 10.))
                    return false;
        }
    }
    const auto gain = [](double k) { return k > 0. && k <= 3.e5; };
    return gain(p.b[1][left]) && p.b[1][left] == -p.b[1][right] && gain(p.b[2][tail_a]) &&
           p.b[2][tail_a] == p.b[2][tail_b] && gain(p.b[3][tail_a]) &&
           p.b[3][tail_a] == -p.b[3][tail_b] && p.b[1][tail_a] == 0. && p.b[1][tail_b] == 0. &&
           p.b[2][left] == 0. && p.b[2][right] == 0. && p.b[3][left] == 0. && p.b[3][right] == 0.;
}

// Five independent motor changes. Motor 5 absorbs their opposite sum.
// 达到同样的滚转力矩只需要两舵之差，不能假设两侧剩余行程相同。
Region reduce(const F11Problem& p, const EffectorValues& x, const StationValues& up) noexcept
{
    Region region{};
    const auto low = [&](unsigned j) { return p.lo[j] - x[j]; };
    const auto high = [&](unsigned j) { return p.hi[j] - x[j]; };
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        auto& motor = region.constraint[j];
        motor.lower = low(j);
        motor.upper = high(j);
        if (j == last_motor)
            motor.a.fill(-1.);
        else
            motor.a[j] = 1.;
    }
    auto& roll = region.constraint[F11_STATIONS];
    const double roll_gain = p.b[1][left];
    roll.lower = roll_gain * (low(left) - high(right));
    roll.upper = roll_gain * (high(left) - low(right));

    // Pitch uses the sum of the two tail deflections, yaw their
    // difference. Scale the inverse mix without dividing by a small gain.
    const double pitch_gain = p.b[2][tail_a], yaw_gain = p.b[3][tail_a];
    const double peak = std::max(pitch_gain, yaw_gain);
    const double pitch_weight = yaw_gain / peak, yaw_weight = pitch_gain / peak;
    const double common = 2. * std::min(pitch_gain, yaw_gain);
    Band& a = region.constraint[F11_STATIONS + 1u];
    Band& b = region.constraint[F11_STATIONS + 2u];
    a.lower = common * low(tail_a);
    a.upper = common * high(tail_a);
    b.lower = common * low(tail_b);
    b.upper = common * high(tail_b);
    for (unsigned j = 0; j < variables; ++j) {
        region.gain[j] = up[j] - up[last_motor];
        roll.a[j] = p.b[1][last_motor] - p.b[1][j];
        const double pitch = pitch_weight * (p.b[2][last_motor] - p.b[2][j]);
        const double yaw = yaw_weight * (p.b[3][last_motor] - p.b[3][j]);
        a.a[j] = pitch + yaw;
        b.a[j] = pitch - yaw;
    }
    return region;
}

bool assign(const F11Problem& p, unsigned j, double value, EffectorValues& result) noexcept
{
    const double tolerance = j < F11_STATIONS ? force_roundoff : 1.e-10;
    if (!(value >= p.lo[j] - tolerance && value <= p.hi[j] + tolerance))
        return false;
    // Resolve rounding at a face before checking the physical equalities.
    result[j] = std::clamp(value, p.lo[j], p.hi[j]);
    return true;
}

// Rebuild from actual station changes. Never rely on a rounded tableau
// coordinate when deciding how far a surface has to move.
bool compensate(const F11Problem& p, const EffectorValues& x, EffectorValues& result) noexcept
{
    const auto required = [&](unsigned axis) {
        double correction = 0.;
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            correction += p.b[axis][j] * (x[j] - result[j]);
        return correction;
    };
    const double diff = required(1) / p.b[1][left];
    const double lower = std::max(p.lo[left] - x[left], p.lo[right] - x[right] + diff);
    const double upper = std::min(p.hi[left] - x[left], p.hi[right] - x[right] + diff);
    if (!(lower <= upper + 1.e-10))
        return false;
    // The least squared motion at a given differential is a symmetric
    // change. Translate both together only as far as the tight side needs.
    const double dl =
        lower < upper ? std::clamp(.5 * diff, lower, upper) : std::midpoint(lower, upper);
    const double sum = required(2) / p.b[2][tail_a];
    const double yaw = required(3) / p.b[3][tail_a];
    return assign(p, left, x[left] + dl, result) &&
           assign(p, right, x[right] + dl - diff, result) &&
           assign(p, tail_a, x[tail_a] + .5 * (sum + yaw), result) &&
           assign(p, tail_b, x[tail_b] + .5 * (sum - yaw), result);
}

bool same_efforts(const F11Problem& p, const EffectorValues& x, const EffectorValues& y) noexcept
{
    for (const auto& row : p.b) {
        double error = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            error += row[j] * (y[j] - x[j]);
        if (!(std::abs(error) <= 1.e-7))
            return false;
    }
    return true;
}
} // namespace

std::optional<SurfaceReserve> surface_reserve(const F11Problem& p, const EffectorValues& x,
                                              const StationValues& up) noexcept
{
    if (!valid(p, x, up))
        return std::nullopt;
    const auto problem = reduce(p, x, up);
    const auto solution = balance::maximize(problem);
    if (!solution)
        return std::nullopt;
    SurfaceReserve result{.peak = x, .pivots = solution->pivots};
    auto& y = result.peak;
    double moved_n = 0.;
    for (unsigned j = 0; j < variables; ++j) {
        if (!assign(p, j, x[j] + solution->shift[j], y))
            return std::nullopt;
        moved_n += y[j] - x[j];
    }
    if (!assign(p, last_motor, x[last_motor] - moved_n, y) || !compensate(p, x, y) ||
        !same_efforts(p, x, y))
        return std::nullopt;
    result.baseline_up_n = std::inner_product(up.begin(), up.end(), x.begin(), 0.);
    result.peak_up_n = std::inner_product(up.begin(), up.end(), y.begin(), 0.);
    result.upper_bound_n = result.baseline_up_n + solution->upper_gain_n;
    if (!(result.peak_up_n >= result.baseline_up_n - force_roundoff &&
          result.peak_up_n <= result.upper_bound_n + force_roundoff &&
          result.upper_bound_n - result.peak_up_n <= 1.e-6))
        return std::nullopt;
    if (result.peak_up_n < result.baseline_up_n) {
        result.peak = x;
        result.peak_up_n = result.baseline_up_n;
    }
    result.upper_bound_n = std::max(result.peak_up_n, result.upper_bound_n);
    return result;
}
} // namespace opentriplex
