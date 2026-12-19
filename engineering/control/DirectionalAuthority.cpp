// SPDX-License-Identifier: GPL-3.0-or-later
// 六站单轴分力极值 / A bounded linear allocation with one sum constraint.
#include "DirectionalAuthority.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr double total_tolerance_n = 1.e-8;

bool valid_projection(const StationValues& projection) noexcept
{
    for (double coefficient : projection)
        if (!(coefficient >= -1. && coefficient <= 1.))
            return false;
    return true;
}

// Six fixed entries, at most 15 comparisons. Equal projections retain
// ascending station order in either direction.
using Order = std::array<unsigned, F11_STATIONS>;
Order order(const StationValues& projection, bool descending) noexcept
{
    Order result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        unsigned j = i;
        while (j > 0u) {
            const double prior = projection[result[j - 1u]];
            if (descending ? prior >= projection[i] : prior <= projection[i])
                break;
            result[j] = result[j - 1u];
            --j;
        }
        result[j] = i;
    }
    return result;
}

// 从每站的下限开始。Moving any available newton from a worse
// projection to a better one preserves the total and improves the
// objective. Fill the best remaining station first, breaking ties by
// ascending station number for both endpoints. At most six passes.
StationValues distribute(const ThrustTravel& box, const StationValues& projection, double total,
                         bool maximize) noexcept
{
    if (total == box.maximum)
        return box.upper;
    auto thrust = box.lower;
    double remaining = total - box.minimum;
    for (unsigned best : order(projection, maximize)) {
        if (remaining <= 0.)
            break;
        const double room = box.upper[best] - thrust[best];
        if (remaining < room) {
            thrust[best] = std::min(box.upper[best], thrust[best] + remaining);
            break;
        }
        thrust[best] = box.upper[best];
        remaining -= room;
    }
    return thrust;
}

double total_thrust(const StationValues& thrust) noexcept
{
    return std::accumulate(thrust.begin(), thrust.end(), 0.);
}

double vertical_force(const StationValues& projection, const StationValues& thrust) noexcept
{
    return std::inner_product(projection.begin(), projection.end(), thrust.begin(), 0.);
}

// 从两侧找第一个满足升力下限的总量。To raise lift using the least
// change in total, add the strongest positive projections from the
// lower corner, or remove the most negative ones from the upper corner.
// Only the crossing station can need a fractional stroke.
std::optional<double> supported_edge(const ThrustTravel& box, const StationValues& projection,
                                     double required, bool upper_edge) noexcept
{
    auto thrust = upper_edge ? box.upper : box.lower;
    double before = vertical_force(projection, thrust);
    if (before >= required)
        return total_thrust(thrust);
    for (unsigned i : order(projection, !upper_edge)) {
        if (upper_edge ? projection[i] >= 0. : projection[i] <= 0.)
            break;
        const double from = thrust[i];
        thrust[i] = upper_edge ? box.lower[i] : box.upper[i];
        const double after = vertical_force(projection, thrust);
        if (after >= required) {
            // before < required <= after. Divide only on a bracketed
            // stroke, even when an individual cosine is nearly zero.
            const double fraction = (required - before) / (after - before);
            thrust[i] = std::lerp(from, thrust[i], fraction);
            return total_thrust(thrust);
        }
        before = after;
    }
    return std::nullopt;
}

// Reconstruct the force from the actual witness. Never widen a
// station's power ceiling or slew window to absorb a rounding residual.
bool evaluate(const ThrustTravel& box, const StationValues& projection, const StationValues& thrust,
              double total, double& force) noexcept
{
    double sum = 0.;
    force = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (!(box.lower[i] <= thrust[i] && thrust[i] <= box.upper[i]))
            return false;
        sum += thrust[i];
        force += projection[i] * thrust[i];
    }
    return std::abs(sum - total) <= total_tolerance_n;
}
} // namespace

std::optional<DirectionalAuthority> directional_authority(const StationValues& projection,
                                                          const StationValues& previous_n,
                                                          const std::optional<ThrustLimits>& limits,
                                                          double total_n) noexcept
{
    const auto travel = thrust_travel(previous_n, limits);
    if (!travel)
        return std::nullopt;
    const auto& box = *travel;
    if (!valid_projection(projection) || !std::isfinite(total_n) ||
        total_n < box.minimum - total_tolerance_n || total_n > box.maximum + total_tolerance_n)
        return std::nullopt;
    const double total = std::clamp(total_n, box.minimum, box.maximum);
    DirectionalAuthority result{};
    result.minimum_thrust_n = distribute(box, projection, total, false);
    result.maximum_thrust_n = distribute(box, projection, total, true);
    if (!evaluate(box, projection, result.minimum_thrust_n, total, result.minimum_n) ||
        !evaluate(box, projection, result.maximum_thrust_n, total, result.maximum_n))
        return std::nullopt;
    // With nearly equal coefficients the dot products can cross by a
    // final rounding unit. Keep each reported endpoint with its witness.
    if (result.minimum_n > result.maximum_n) {
        if (result.minimum_n - result.maximum_n > total_tolerance_n)
            return std::nullopt;
        std::swap(result.minimum_n, result.maximum_n);
        std::swap(result.minimum_thrust_n, result.maximum_thrust_n);
    }
    return result;
}

std::optional<SupportedTotals> supported_totals(const StationValues& projection,
                                                const StationValues& previous_n,
                                                const std::optional<ThrustLimits>& limits,
                                                double required_up_n) noexcept
{
    const auto travel = thrust_travel(previous_n, limits);
    if (!travel)
        return std::nullopt;
    const auto& box = *travel;
    if (!(required_up_n >= 0. && required_up_n <= 100000.) || !valid_projection(projection))
        return std::nullopt;
    // A zero-cosine station stays at its lower stop in the smallest
    // maximum-lift solution, even if it can provide useful forward force.
    auto best = box.lower;
    auto end_of_peak = box.upper;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (projection[i] > 0.)
            best[i] = box.upper[i];
        if (projection[i] < 0.)
            end_of_peak[i] = box.lower[i];
    }
    SupportedTotals result{.best_total_n = total_thrust(best),
                           .best_maximum_n = total_thrust(end_of_peak),
                           .maximum_up_n = vertical_force(projection, best)};
    if (result.maximum_up_n < required_up_n)
        return result;

    const auto low = supported_edge(box, projection, required_up_n, false);
    const auto high = supported_edge(box, projection, required_up_n, true);
    if (!low || !high || *low > result.best_total_n || *high < result.best_maximum_n)
        return std::nullopt;
    result.minimum_n = *low;
    result.maximum_n = *high;
    result.possible = true;
    return result;
}
} // namespace opentriplex
