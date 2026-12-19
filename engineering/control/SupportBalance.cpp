// SPDX-License-Identifier: GPL-3.0-or-later
#include "SupportBalance.hpp"
#include "MomentReserve.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr double tolerance_n = 1.e-8;
constexpr double rounding_margin_n = 1.e-7;

bool valid(const F11Problem& p, const BalanceRequest& x) noexcept
{
    if (!(x.required_up_n >= 0. && x.required_up_n <= 100000. && x.horizontal_budget_n >= 0. &&
          x.horizontal_budget_n <= 100000.))
        return false;
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        const bool motor = j < F11_STATIONS;
        if (!(p.lo[j] >= (motor ? 0. : -.6) && p.hi[j] <= (motor ? 7000. : .6) &&
              x.allocated[j] >= p.lo[j] && x.allocated[j] <= p.hi[j] &&
              p.b[0][j] == (motor ? 1. : 0.)))
            return false;
        for (unsigned i = 1; i < 4; ++i)
            if (!(std::abs(p.b[i][j]) <= (motor ? 10. : 3.e5)))
                return false;
        if (motor && !(std::abs(x.minimum_up[j]) <= 1. && std::abs(x.along[j]) <= 1. &&
                       std::abs(x.right[j]) <= 1.))
            return false;
    }
    return true;
}

double lift(const StationValues& projection, const EffectorValues& command) noexcept
{
    return std::inner_product(projection.begin(), projection.end(), command.begin(), 0.);
}

// At a fixed total, subtracting a common slope from all projections
// changes no achievable gain. Bounding the remaining six terms separately
// gives an upper bound. Its tightest value occurs at a station slope.
double sum_bound(const F11Problem& p, const BalanceRequest& x, double before) noexcept
{
    double best = 100000.;
    for (const double common : x.minimum_up) {
        double bound = before;
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            const double slope = x.minimum_up[j] - common;
            const double stop = slope > 0. ? p.hi[j] : p.lo[j];
            bound += slope * (stop - x.allocated[j]);
        }
        best = std::min(best, bound);
    }
    return best;
}

bool movable_surfaces(const F11Problem& problem) noexcept
{
    for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j)
        if (problem.hi[j] > problem.lo[j])
            for (unsigned i = 1; i < 4; ++i)
                if (problem.b[i][j] != 0.)
                    return true;
    return false;
}

bool same_effort(const F11Problem& p, const EffectorValues& original,
                 const EffectorValues& proposed) noexcept
{
    for (const auto& row : p.b) {
        double delta = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
            if (!(proposed[j] >= p.lo[j] && proposed[j] <= p.hi[j]))
                return false;
            delta += row[j] * (proposed[j] - original[j]);
        }
        if (!(std::abs(delta) <= rounding_margin_n))
            return false;
    }
    return true;
}

BalanceStatus attempt(const F11Problem& p, const BalanceRequest& x, const EffectorValues& peak,
                      BalanceStatus mode, SupportBalance& y) noexcept
{
    const double upper = lift(x.minimum_up, peak);
    if (!(upper >= x.required_up_n))
        return BalanceStatus::MomentLimited;
    if (upper > y.sum_upper_n + tolerance_n || !(upper > y.before_up_n))
        return BalanceStatus::Unverified;
    // Only use the necessary part of the path to the witness. Both
    // endpoints share the same four efforts and obey the same bounds.
    const double goal = std::min(upper, x.required_up_n + rounding_margin_n);
    const double share = (goal - y.before_up_n) / (upper - y.before_up_n);
    EffectorValues candidate{};
    for (unsigned j = 0; j < F11_EFFECTORS; ++j)
        candidate[j] = std::lerp(x.allocated[j], peak[j], share);
    const double after = lift(x.minimum_up, candidate);
    if (!(after >= x.required_up_n) || !same_effort(p, x.allocated, candidate))
        return BalanceStatus::Unverified;
    double along = 0., right = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double shift = candidate[j] - x.allocated[j];
        along += x.along[j] * shift;
        right += x.right[j] * shift;
    }
    if (std::hypot(along, right) > x.horizontal_budget_n)
        return BalanceStatus::HorizontalLimit;
    y.command = candidate;
    y.after_up_n = after;
    y.delta_along_n = along;
    y.delta_right_n = right;
    return mode;
}
} // namespace

std::optional<SupportBalance> balance_support(const F11Problem& p, const BalanceRequest& x) noexcept
{
    if (!valid(p, x))
        return std::nullopt;
    SupportBalance y{.command = x.allocated};
    y.before_up_n = y.after_up_n = lift(x.minimum_up, x.allocated);
    y.sum_upper_n = sum_bound(p, x, y.before_up_n);
    if (y.before_up_n >= x.required_up_n) {
        y.status = BalanceStatus::Supported;
        return y;
    }
    if (y.sum_upper_n + tolerance_n < x.required_up_n) {
        y.status = BalanceStatus::SumLimited;
        return y;
    }

    // First exhaust the available motor geometry with all surfaces fixed.
    StationValues thrust{};
    std::copy_n(x.allocated.begin(), F11_STATIONS, thrust.begin());
    const auto motor = moment_reserve(p, thrust, x.minimum_up);
    if (motor) {
        y.motor_vertices = motor->evaluations;
        auto peak = x.allocated;
        std::copy(motor->peak_n.begin(), motor->peak_n.end(), peak.begin());
        y.status = attempt(p, x, peak, BalanceStatus::Motors, y);
        if (y.changed())
            return y;
    }
    if (!movable_surfaces(p))
        return y;
    // Only a complete compensation is considered. A clipped tail or
    // a one-sided roll limit may eliminate the apparent motor gain.
    const auto coordinated = surface_reserve(p, x.allocated, x.minimum_up);
    if (!coordinated) {
        if (y.status != BalanceStatus::HorizontalLimit)
            y.status = BalanceStatus::Unverified;
        return y;
    }
    y.surface_pivots = coordinated->pivots;
    y.status = attempt(p, x, coordinated->peak, BalanceStatus::Coordinated, y);
    if (y.status == BalanceStatus::MomentLimited && coordinated->upper_bound_n >= x.required_up_n)
        y.status = BalanceStatus::Unverified;
    return y;
}
} // namespace opentriplex
