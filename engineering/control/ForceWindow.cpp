// SPDX-License-Identifier: GPL-3.0-or-later
// Signed force extremes with one supporting-force constraint and no fixed total.
#include "ForceWindow.hpp"
#include "ThrustBounds.hpp"
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
double force(const StationValues& axis, const StationValues& split) noexcept
{
    return std::inner_product(axis.begin(), axis.end(), split.begin(), 0.);
}

// A nearly horizontal motor can contribute only 1e-10 N beside a
// kilonewton of lift. Subtracting two rounded totals then produces a
// large error in its stroke. Accumulate the margin around the floor
// directly, retaining the low parts of both products and additions.
double margin(const StationValues& support, const StationValues& split, double floor) noexcept
{
    double sum = -floor, correction = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double term = support[i] * split[i];
        const double next = sum + term;
        correction += std::fma(support[i], split[i], -term);
        correction += std::abs(sum) >= std::abs(term) ? (sum - next) + term : (term - next) + sum;
        sum = next;
    }
    return sum + correction;
}

struct Stroke {
    unsigned station{};
    double stop_n{};
    // Gain in objective force per newton of support spent, in binary form.
    double fraction{};
    int exponent{};
};

// The direct ratio can overflow for a nearly horizontal motor, while
// cross-products can underflow. Only divide mantissas in [0.5, 1).
Stroke stroke(unsigned i, double stop, double gain, double cost) noexcept
{
    int gain_exp{}, cost_exp{}, adjustment{};
    const double g = std::frexp(std::abs(gain), &gain_exp);
    const double c = std::frexp(std::abs(cost), &cost_exp);
    const double fraction = std::frexp(g / c, &adjustment);
    return {i, stop, fraction, gain_exp - cost_exp + adjustment};
}

bool better(const Stroke& a, const Stroke& b) noexcept
{
    return a.exponent != b.exponent ? a.exponent > b.exponent : a.fraction > b.fraction;
}

// From a feasible stop to an infeasible one. Only the crossing motor
// needs a partial stroke. Recheck the actual dot product after rounding.
void trim(const StationValues& support, StationValues& split, unsigned i, double start,
          double before, double after, double floor) noexcept
{
    const auto supported = [&]() {
        return force(support, split) >= floor && margin(support, split, floor) >= 0.;
    };
    if (after < 0.)
        split[i] = std::lerp(start, split[i], before / (before - after));
    if (supported())
        return;
    split[i] = std::nextafter(split[i], start);
    if (supported())
        return;

    // Interpolation rounded to the unsupported side. Bisect from the
    // last feasible stop. The initial stroke is at most 400 N, so 48
    // halvings leave less than 2e-12 N before machine rounding.
    double good = start, bad = split[i];
    for (unsigned step = 0; step < 48u; ++step) {
        const double probe = std::midpoint(good, bad);
        if (probe == good || probe == bad)
            break;
        split[i] = probe;
        if (supported())
            good = probe;
        else
            bad = probe;
    }
    split[i] = good;
}

// 从升力最大的一角出发。优先调整损失同等升力时收益最大的电机。
// An exchange of equal support from a worse stroke to a better one
// improves the objective. Ties retain the earlier station number.
StationValues endpoint(const StationValues& projection, const StationValues& support,
                       const ThrustTravel& box, StationValues split, double floor,
                       bool maximize) noexcept
{
    std::array<Stroke, F11_STATIONS> order{};
    unsigned count = 0u;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (projection[i] == 0.)
            continue;
        const bool raise = maximize == (projection[i] > 0.);
        const double stop = raise ? box.upper[i] : box.lower[i];
        if (stop == split[i])
            continue;
        if (support[i] == 0.) {
            split[i] = stop;
            continue;
        }
        const auto move = stroke(i, stop, projection[i], support[i]);
        unsigned at = count++;
        while (at != 0u && better(move, order[at - 1u])) {
            order[at] = order[at - 1u];
            --at;
        }
        order[at] = move;
    }

    double available = margin(support, split, floor);
    for (unsigned k = 0; k < count && available > 0.; ++k) {
        const unsigned i = order[k].station;
        const double start = split[i];
        split[i] = order[k].stop_n;
        const double after = margin(support, split, floor);
        if (after < 0. || force(support, split) < floor) {
            trim(support, split, i, start, available, after, floor);
            break;
        }
        available = after;
    }
    return split;
}
} // namespace

std::optional<ForceWindow> force_window(const StationValues& projection,
                                        const StationValues& support,
                                        const StationValues& previous_n,
                                        const std::optional<ThrustLimits>& limits,
                                        double minimum_support_n) noexcept
{
    const auto box = thrust_travel(previous_n, limits);
    if (!box || !(minimum_support_n >= 0. && minimum_support_n <= 100000.))
        return std::nullopt;
    auto peak = box->lower;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (!(std::abs(projection[i]) <= 1. && std::abs(support[i]) <= 1.))
            return std::nullopt;
        if (support[i] > 0.)
            peak[i] = box->upper[i];
    }
    if (force(support, peak) < minimum_support_n)
        return std::nullopt;

    ForceWindow result{};
    result.low_split_n = endpoint(projection, support, *box, peak, minimum_support_n, false);
    result.high_split_n = endpoint(projection, support, *box, peak, minimum_support_n, true);
    result.lower_n = force(projection, result.low_split_n);
    result.upper_n = force(projection, result.high_split_n);
    return result;
}
} // namespace opentriplex
