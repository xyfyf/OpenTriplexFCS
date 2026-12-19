// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"

namespace opentriplex
{
// The step is bounded in the horizontal plane as well as in actuator
// space. This research budget is independent of the sum residual.
inline constexpr double horizontal_transfer_budget_n = 150.;

// Used after the nominal solve, before evaluating final tilt and voting.
[[nodiscard]] bool rebalance_allocation(const F11Problem& problem, const F11Sense& sample,
                                        const F11Flight& flight, F11Action& action) noexcept;

// Rebuild the original shortage and force changes from the readback.
// This checks what was issued and does not assume an optimizer is correct.
[[nodiscard]] bool review_balance(const F11Sense& sample, const F11Actuators& previous,
                                  const F11ThrustLimits& limits, const F11Actuators& command,
                                  const OtVectorReport& vector,
                                  const OtBalanceReport& report) noexcept;

// Implementation next to the independent physical-effort reconstruction.
[[nodiscard]] bool equivalent_efforts(const F11Sense& sample, const F11Actuators& original,
                                      const F11Actuators& command) noexcept;
} // namespace opentriplex
