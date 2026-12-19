// SPDX-License-Identifier: GPL-3.0-or-later
// 维持原有总推力与力矩，优先通过电机之间的负载转移补齐向上分力。
#pragma once
#include "SurfaceReserve.hpp"

namespace opentriplex
{
struct BalanceRequest {
    EffectorValues allocated{};
    StationValues minimum_up{};     // signed worst fraction on each path
    StationValues along{}, right{}; // horizontal axes at the measured angles
    double required_up_n{}, horizontal_budget_n{};
};

enum class BalanceStatus {
    Supported,       // the original allocation already covers the floor
    SumLimited,      // even ignoring moments, this total cannot cover it
    MomentLimited,   // available moment-preserving shifts cannot cover it
    HorizontalLimit, // proposed shifts spend too much horizontal force
    Unverified,      // no verified improving solution within the solve limits
    Motors,          // changed thrusts, surfaces fixed
    Coordinated      // compensated motor moments with the surface pairs
};

struct SupportBalance {
    BalanceStatus status{BalanceStatus::Unverified};
    EffectorValues command{};
    double before_up_n{}, after_up_n{}, delta_along_n{}, delta_right_n{};
    double sum_upper_n{};
    unsigned motor_vertices{}, surface_pivots{};

    [[nodiscard]] bool changed() const noexcept
    {
        return status == BalanceStatus::Motors || status == BalanceStatus::Coordinated;
    }
};

// The input must already be a feasible bounded allocation. The supplied
// target is deliberately ignored. Preserve what the actuators achieved,
// including an existing effort residual. No partial repair is issued.
[[nodiscard]] std::optional<SupportBalance> balance_support(const F11Problem& problem,
                                                            const BalanceRequest& request) noexcept;
} // namespace opentriplex
