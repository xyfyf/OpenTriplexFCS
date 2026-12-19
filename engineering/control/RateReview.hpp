// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "pilot11.h"

namespace opentriplex
{
struct FlightOutput;
// The single-frame check can verify the decomposition of a demand.
// Only the pre-update pilot can verify its filter and integration history.
[[nodiscard]] bool matches_rates(const F11Sense& sample, const F11Flight& flight,
                                 const F11Action& action) noexcept;
[[nodiscard]] bool review_rate_history(const F11Sense& sample, const OtRateSchedule& schedule,
                                       const OtRateHistory& previous, uint32_t frame, bool hold,
                                       bool repeated_readback,
                                       const F11LaneFeedback& feedback) noexcept;
[[nodiscard]] bool review_rate_demand(const F11Sense& sample, const OtRateSchedule& schedule,
                                      const OtRateHistory& previous, const OtRate& prior,
                                      const FlightOutput& out, bool repeated_readback) noexcept;
} // namespace opentriplex
