// SPDX-License-Identifier: GPL-3.0-or-later
// Internal checks shared by the staged computer and timed executive.
#pragma once
#include "FlightController.hpp"

namespace opentriplex
{
[[nodiscard]] bool review_yaw(const F11YawHistory& previous, const F11YawHistory& staged,
                              const FlightOutput& command) noexcept;
[[nodiscard]] bool review_stop(const OtPlan& plan, const OtCursor& cursor,
                               const LaneSample& measurement, const FlightOutput& command) noexcept;
} // namespace opentriplex
