// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "DynamicRecovery.hpp"
#include "rate.h"

namespace opentriplex
{
// Body rate targets in rad/s. The caller supplies propulsive force
// requests, not a collective that could mask missing vertical thrust.
struct RateSample {
    uint32_t frame{};
    bool fresh{};
    F11Sense sense{};
    double forward_n{}, up_n{};
    std::array<double, 3> target_rad_s{};
    std::optional<double> return_tilt_rad{};
    double assist_support{};
};
struct RateFrame {
    uint32_t frame{};
    std::array<RateSample, 3> lane{};
    F11ThrustLimits limits{};
};

// Triplex rate loop for the isolated recovery experiment. The caller
// supplies principal inertias. No route tracking or mode switch.
class RateRecovery final
{
  public:
    [[nodiscard]] bool start(Configuration type, const F11Actuators& previous, uint32_t frame,
                             std::array<double, 3> inertia_kg_m2,
                             ActuatorResponse response = {},
                             std::array<double, 3> gains = {10., 10., 3.2}) noexcept;
    [[nodiscard]] PreviewStatus step(const RateFrame& frame, RecoveryPreview& out) noexcept;
    [[nodiscard]] const std::array<OtRate, 3>& rate_state() const noexcept { return history_; }

  private:
    DynamicRecovery allocator_{};
    std::array<double, 3> inertia_{};
    std::array<double, 3> gains_{};
    std::array<OtRate, 3> history_{};
    bool active_{};
};
} // namespace opentriplex
