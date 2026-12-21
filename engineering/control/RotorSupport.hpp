// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"
#include <optional>

namespace opentriplex
{
struct LaneSample;

// Project the six feedback vectors onto local up. No command, motor
// rating or assumed common tilt can substitute for a measured force.
[[nodiscard]] std::optional<double> measured_rotor_fraction(const LaneSample& lane,
                                                            double mass_kg) noexcept;

// Measured vertical component and a one-command upper bound on common
// tilt for level support. Optional next-command limits reduce capacity
// before tilt scheduling. They cannot establish actual thrust delivery.
// Failed or differently tilted stations use the separate degraded law.
[[nodiscard]] bool rotor_support(const F11Sense& sample, const F11Actuators& previous,
                                 OtRotorSupport& result,
                                 const F11ThrustLimits& limits = {}) noexcept;

// Only the tilt ceiling can reflect a scheduled negative acceleration.
// The level-flight capability flag and measured fractions stay unchanged.
[[nodiscard]] bool scheduled_support(const F11Sense& sample, const F11Flight& flight,
                                     OtRotorSupport& result) noexcept;
} // namespace opentriplex
