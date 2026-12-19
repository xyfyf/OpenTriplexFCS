// SPDX-License-Identifier: GPL-3.0-or-later
// Private helpers shared by lift prediction, allocation and command checks.
#pragma once
#include "flight11.h"

namespace opentriplex
{
[[nodiscard]] bool valid_thrust_bounds(const F11Actuators& previous,
                                       const F11ThrustLimits& limits) noexcept;
[[nodiscard]] double thrust_upper_bound(const F11Actuators& previous, const F11ThrustLimits& limits,
                                        unsigned station) noexcept;
} // namespace opentriplex
