// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"
#include <optional>

namespace opentriplex
{
// Seconds and rad/s. Defaults match the synthetic plant.
struct ActuatorResponse {
    double thrust_tau{.045}, surface_tau{.05}, tilt_tau{.18}, tilt_rate{.45};
    [[nodiscard]] bool valid() const noexcept;

    // One 5 ms hold, starting at measured feedback. An unpowered rotor
    // still produces decaying thrust. A jam freezes the measured position.
    [[nodiscard]] std::optional<F11Actuators>
    predict(const F11Sense& sample, const F11Actuators& command) const noexcept;
};
} // namespace opentriplex
