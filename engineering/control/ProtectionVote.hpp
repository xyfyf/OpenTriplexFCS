// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "wing.h"

namespace wing
{
// Applies only to the extra energy and lateral guards. Other authority,
// phase, navigation and actuator agreement remain mandatory.
enum class Preference { Either, First, Second, Conflict };
[[nodiscard]] Preference compare_protection(const OtWingCommand& a, const OtWingCommand& b,
                                            bool two_remaining) noexcept;
} // namespace wing
