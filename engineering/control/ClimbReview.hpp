// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"

namespace opentriplex
{
// Rebuild the request *before* clipping. Otherwise two different
// requests above the same limit produce identical permitted climb.
struct EnergyReference {
    uint32_t frame{};
    unsigned measured_protection{};
    double target_height_m{}, target_climb_mps{}, target_tas_mps{};
    double total_error_j_kg{}, requested_climb_mps{};
};

[[nodiscard]] bool original_climb_matches(const F11Sense& sample, const F11Law& before,
                                          const EnergyReference& reference) noexcept;
[[nodiscard]] double observed_bank(const F11Sense& sample) noexcept;

struct IssuedClimb {
    double speed_mps{}, feed_mps2{};
    bool supported{};
};
// Compare the issued climb against each supporter's own air-path power.
// Use the staged bank only after the complete command has been selected.
[[nodiscard]] bool review_climb_vote(const F11Sense& sample, const F11Law& staged,
                                     const F11Actuators& previous, const F11ThrustLimits& limits,
                                     double floor_fraction, const F11ClimbConstraint& reported,
                                     const IssuedClimb& issued) noexcept;
} // namespace opentriplex
