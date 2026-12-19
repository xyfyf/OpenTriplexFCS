// SPDX-License-Identifier: GPL-3.0-or-later
#include "IntegralBudget.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace opentriplex
{
namespace
{
struct Axis {
    double retained{}, candidate{}, unwound{};
    double inertia{}, extra_nm{}, unwind_nm{};

    double accepted(double fraction) const noexcept
    {
        return std::lerp(unwound, candidate, fraction);
    }

    bool fits(double fraction) const noexcept
    {
        const double value = accepted(fraction);
        // Check both the remaining allowance and the change the controller
        // will see. Subtraction across zero can round differently.
        return std::abs(value - unwound) * inertia <= extra_nm - unwind_nm &&
               std::abs(value - retained) * inertia <= extra_nm;
    }
};

using Axes = std::array<Axis, 3>;

bool valid(const IntegralRequest& x) noexcept
{
    if (!(x.box_scale >= 0. && x.box_scale <= 1.e9))
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (!(std::abs(x.retained_rad_s2[i]) <= 1. && std::abs(x.candidate_rad_s2[i]) <= 1. &&
              x.inertia_kg_m2[i] >= 1. && x.inertia_kg_m2[i] <= 1.e6 && x.floor_nm[i] >= .01 &&
              x.floor_nm[i] <= 1.e5))
            return false;
    return true;
}

// 若浮点插值把某轴推到预算外，只收紧共同系数，保持三轴新增量的方向。
// The admissible fractions form an interval starting at zero. A small
// growth on a large trim can span many adjacent fractions before the
// rounded integral changes, so a fixed-size bisection bounds the work.
double fit_rounded(const Axes& axes, double proposed) noexcept
{
    const auto fits = [&](double fraction) {
        return axes[0].fits(fraction) && axes[1].fits(fraction) && axes[2].fits(fraction);
    };
    if (proposed == 0. || fits(proposed))
        return proposed;
    double low = 0., high = std::nextafter(proposed, 0.);
    if (fits(high))
        return high;
    for (int step = 0; step < std::numeric_limits<double>::digits; ++step) {
        const double middle = std::midpoint(low, high);
        if (middle == low || middle == high)
            break;
        if (fits(middle))
            low = middle;
        else
            high = middle;
    }
    return low;
}
} // namespace

std::optional<IntegralBudget> limit_integral(const IntegralRequest& x) noexcept
{
    if (!valid(x))
        return std::nullopt;
    IntegralBudget result{};
    Axes axes{};
    const double spare = std::max(0., x.box_scale - 1.);
    double fraction = 1.;
    for (unsigned i = 0; i < axes.size(); ++i) {
        auto& a = axes[i];
        a.retained = x.retained_rad_s2[i];
        a.candidate = x.candidate_rad_s2[i];
        a.inertia = x.inertia_kg_m2[i];
        a.extra_nm = spare * x.floor_nm[i];

        // 退积分优先。若候选值越过零，先支付退到零的力矩，
        // 余下反向增长与另外两轴一起按同一比例缩放。
        a.unwound = std::clamp(a.candidate, std::min(a.retained, 0.), std::max(a.retained, 0.));
        a.unwind_nm = std::abs(a.unwound - a.retained) * a.inertia;
        if (a.unwind_nm > a.extra_nm) {
            result.unwind_exceeded_mask |= 1u << i;
            continue; // still collect every axis that exceeds its budget
        }
        const double growth_nm = std::abs(a.candidate - a.unwound) * a.inertia;
        const double remaining_nm = a.extra_nm - a.unwind_nm;
        if (growth_nm > remaining_nm)
            fraction = std::min(fraction, remaining_nm / growth_nm);
    }

    // Extra roll authority cannot pay for a pitch or yaw deficit.
    result.growth_fraction = result.unwind_exceeded_mask ? 0. : fit_rounded(axes, fraction);
    for (unsigned i = 0; i < axes.size(); ++i) {
        result.accepted_rad_s2[i] = axes[i].accepted(result.growth_fraction);
        if (result.accepted_rad_s2[i] != axes[i].candidate)
            result.limited_mask |= 1u << i;
    }
    return result;
}
} // namespace opentriplex
