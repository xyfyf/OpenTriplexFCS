// SPDX-License-Identifier: GPL-3.0-or-later
// 保持总推力的五维有界线性规划。末站吸收其余五站推力增量之和。
#include "SurfacePolytope.hpp"

namespace opentriplex::balance
{
std::optional<Optimum> maximize(const Region& region) noexcept
{
    const auto result = MotorRegion::maximize(region);
    if (!result)
        return std::nullopt;
    return Optimum{result->shift, result->upper_gain, result->pivots};
}
} // namespace opentriplex::balance
