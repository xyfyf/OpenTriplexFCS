// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
// Experimental coaxial pair at the origin, body -Z. The two disks
// carry equal thrust and opposite shaft torque. No yaw credit.
inline constexpr double assist_rating_n = 7000.;
inline constexpr double assist_hold_n = 6600.;
struct AssistFeedback {
    FrameNumber frame{};
    double measured_n{}, available_n{}, bus_limit_kw{};
};

struct AssistedTrim {
    bool balanced{};
    StationValues station_n{};
    double peak_n{}, power_kw{};
};

// Zero CG only. The pair is held at a fixed collective in hover.
// No credit for residual spin-down, aerodynamic support or ground effect.
[[nodiscard]] AssistedTrim assisted_trim(double mass_kg, unsigned motor_mask,
                                         double assist_n) noexcept;
[[nodiscard]] double assist_power(double force_n) noexcept;
} // namespace opentriplex
