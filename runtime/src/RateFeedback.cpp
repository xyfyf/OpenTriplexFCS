// SPDX-License-Identifier: GPL-3.0-or-later
// 本路试算和表决后反馈共用同一积分规则。每次从原始 PID 候选重新取值。
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "RateFeedback.hpp"
#include "IntegralBudget.hpp"
#include "tilt_internal.h"
#include <algorithm>

namespace opentriplex
{
bool close_rate_integral(OtRate& rate, const double (&residual)[4], const F11MomentReport& moments,
                         F11RateBudget& budget) noexcept
{
    double acceleration[3]{};
    for (unsigned i = 0; i < 3u; ++i)
        acceleration[i] = residual[i + 1u] / inertia[i];

    // Stage both decisions before replacing either the integral or
    // diagnostics. The second feedback pass must not integrate twice.
    auto next = rate;
    if (!ot_rate_feedback_limited(&next, acceleration, moments.negative_mask,
                                  moments.positive_mask))
        return false;
    F11RateBudget result{};
    const auto& box = moments.box;
    if (box.active) {
        if (box.active != 1u)
            return false;
        IntegralRequest request{.box_scale = box.minimum_scale};
        for (unsigned i = 0; i < 3u; ++i) {
            request.retained_rad_s2[i] = next.prior_i[i];
            request.candidate_rad_s2[i] = next.integral[i];
            request.inertia_kg_m2[i] = inertia[i];
            request.floor_nm[i] = box.floor_nm[i];
        }
        const auto allowed = limit_integral(request);
        if (!allowed)
            return false;
        std::copy(allowed->accepted_rad_s2.begin(), allowed->accepted_rad_s2.end(), next.integral);
        next.blocked |= allowed->limited_mask;
        result = {allowed->growth_fraction, allowed->limited_mask, allowed->unwind_exceeded_mask};
    }
    rate = next;
    budget = result;
    return true;
}

bool same_rate_budget(const F11RateBudget& a, const F11RateBudget& b) noexcept
{
    return a.growth_fraction == b.growth_fraction && a.limited_mask == b.limited_mask &&
           a.unwind_exceeded_mask == b.unwind_exceeded_mask;
}
} // namespace opentriplex
#endif
