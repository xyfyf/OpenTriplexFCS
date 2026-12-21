// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "pilot11.h"

namespace opentriplex
{
struct FlightOutput;
}

namespace wing
{
// Publication can check the current sample. The pre-update controller can
// additionally rebuild the moving window and the pitot filter.
[[nodiscard]] bool matches_wind_observation(const F11Sense& sample, const F11Flight& flight,
                                            const OtWingCommand& command) noexcept;
[[nodiscard]] bool rebuild_wind(const F11Sense& sample, const OtWing& before, uint32_t frame,
                                const F11WindWitness& witness, bool heading_selected,
                                OtWingCommand& branch, OtEnvelopeLimits limits = {}) noexcept;
} // namespace wing
