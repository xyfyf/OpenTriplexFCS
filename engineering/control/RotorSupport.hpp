// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"

namespace opentriplex
{
// Measured vertical component and a one-command upper bound on common
// tilt for level support. No power, thermal or moment credit is implied.
// Failed or differently tilted stations use the separate degraded law.
[[nodiscard]] bool rotor_support(const F11Sense& sample, const F11Actuators& previous,
                                 OtRotorSupport& result) noexcept;
} // namespace opentriplex
