// SPDX-License-Identifier: GPL-3.0-or-later
// Internal publication review at a frozen measurement.
#pragma once
#include "pilot11.h"
#include <array>
#include <optional>

namespace opentriplex
{
using ControlEffort = std::array<double, 4>;

// Force and three moment changes at the same sample. The aerodynamic
// trim terms cancel. Used when switching from one proposal to another.
[[nodiscard]] std::optional<ControlEffort> effort_change(const F11Sense& sample,
                                                         const F11Actuators& original,
                                                         const F11Actuators& command) noexcept;

// Absolute reconstruction, including the terms omitted by effort_change.
[[nodiscard]] std::optional<ControlEffort> issued_effort(const F11Sense& sample,
                                                         const F11Actuators& command) noexcept;

[[nodiscard]] bool permits_handover(const F11Sense& sample, const F11Action& local,
                                    const F11Actuators& command) noexcept;

[[nodiscard]] bool review_issued_feedback(const F11Sense& sample, const F11Actuators& command,
                                          const F11Law& staged,
                                          const F11LaneFeedback& report) noexcept;
[[nodiscard]] bool empty_feedback(const F11LaneFeedback& report) noexcept;
[[nodiscard]] bool track_recovery(const F11Sense& sample, const F11Action& local,
                                   const F11Actuators& issued, F11Law& staged) noexcept;
} // namespace opentriplex
