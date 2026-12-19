// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "pilot11.h"

namespace opentriplex
{
struct FlightOutput;

[[nodiscard]] F11WindWitness wind_witness(const OtWingCommand& branch,
                                          double acceleration_mps2) noexcept;
[[nodiscard]] bool same_wind_witness(const F11WindWitness& a, const F11WindWitness& b) noexcept;
[[nodiscard]] bool review_wind_vote(const F11Sense& sample, const OtWing& before,
                                    const F11WindWitness& witness, const FlightOutput& out,
                                    bool heading_selected, bool selected) noexcept;
} // namespace opentriplex
