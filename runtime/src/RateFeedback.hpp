// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"

namespace opentriplex
{
[[nodiscard]] bool close_rate_integral(OtRate& rate, const double (&residual)[4],
                                       const F11MomentReport& moments,
                                       F11RateBudget& budget) noexcept;
[[nodiscard]] bool same_rate_budget(const F11RateBudget& a, const F11RateBudget& b) noexcept;
} // namespace opentriplex
