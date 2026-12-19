// SPDX-License-Identifier: GPL-3.0-or-later
// 固定翼保速 / Local climb relief for sustained energy loss in wing flight.
// One invocation per accepted 5 ms sample. The owner detects frame gaps
// and stages the returned history alongside the rest of that lane.
#pragma once
#include "wing.h"

namespace wing
{
struct EnergySample {
    bool enabled{};        // wing control owns climb, no opposing overspeed demand
    bool fresh{};          // first frame or discontinuity, derivative not credible
    bool thrust_limited{}; // upper propulsion bound or positive allocation residual
    double tas_mps{}, target_mps{}, tas_rate_mps2{};
    double requested_w_kg{}, measured_w_kg{}; // specific total energy rates
    double climb_demand_mps{};                // positive up, after other protections
};

// On rejection neither the lane history nor its report changes. A valid
// disabled sample clears local history and passes the climb input through.
// The protection can remove a positive climb request but never add descent.
[[nodiscard]] bool protect_energy(const EnergySample& sample, OtEnergyHistory& history,
                                  OtEnergyProtection& report) noexcept;
[[nodiscard]] bool valid_energy_history(const OtEnergyHistory& history) noexcept;
[[nodiscard]] bool valid_energy_report(const OtEnergyProtection& report) noexcept;
} // namespace wing
