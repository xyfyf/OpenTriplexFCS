// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "modes.h"

namespace wing
{
// Applies only to the extra energy and lateral guards. Other authority,
// phase, navigation and actuator agreement remain mandatory.
enum class Preference { Either, First, Second, Conflict };
// 先确定同组，再核对整条指令。Two matching observations may each
// limit a different axis. A third complete proposal can satisfy both.
[[nodiscard]] bool compatible_guards(const OtWingCommand& a, const OtWingCommand& b,
                                     bool two_remaining) noexcept;
[[nodiscard]] bool respects_guards(const OtWingCommand& proposal,
                                   const OtWingCommand& supporter) noexcept;
[[nodiscard]] Preference compare_protection(const OtWingCommand& a, const OtWingCommand& b,
                                            bool two_remaining) noexcept;

// 调速表决 / Borrow the actual route command and the local speed evidence.
// Segment and actuator agreement are checked separately by the pilot.
struct TurnReference {
    const OtSetpoint& route;
    const OtModeReport& guidance;
};
[[nodiscard]] bool compatible_turns(const OtPlan& plan, TurnReference a, TurnReference b,
                                    bool two_remaining) noexcept;
[[nodiscard]] bool respects_turn(TurnReference proposal, TurnReference supporter) noexcept;
} // namespace wing
