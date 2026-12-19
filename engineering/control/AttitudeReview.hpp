// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "AttitudeCommand.hpp"
#include "flight11.h"

namespace opentriplex
{
struct FlightOutput;

// One branch before voting. The standalone check has only the claimed
// origin. The computer rechecks that origin against committed memory.
[[nodiscard]] bool matches_attitude(const F11Sense& sample, const F11Flight& flight,
                                    const F11Action& action) noexcept;
[[nodiscard]] bool review_attitude(const F11Sense& sample, const F11Law& before,
                                   const OtAttitudeHistory& issued, const OtAttitudeLimits& limits,
                                   const FlightOutput& out) noexcept;

// Reconstruction stop point in tilt_law11.cpp. No allocator, PID or
// integration state is committed by this calculation.
struct TrimTargets {
    double roll_rad{}, pitch_rad{};
};
[[nodiscard]] TrimTargets attitude_targets(const F11Sense& sample, F11Law prior,
                                           const F11Target& target, double climb_accel,
                                           const F11Action& branch) noexcept;
} // namespace opentriplex
