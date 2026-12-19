// SPDX-License-Identifier: GPL-3.0-or-later
// 同一套指令满足三轴力矩增量 / One signed roll, pitch and yaw increment.
#pragma once
#include "SurfaceReserve.hpp"

namespace opentriplex
{
using MomentVector = std::array<double, 3>; // roll, pitch, yaw in N m

struct MomentRay {
    EffectorValues command{}; // absolute thrusts [N] and surface positions [rad]
    double scale{}, upper_scale{};
    unsigned pivots{};
};

// Maximize t >= 0 such that the change in all three achieved moments is
// t * requested_nm. Keep the achieved collective and the support floor.
// The largest absolute request component must be in [0.01, 100000] N m.
// A valid zero margin returns the original command. Invalid input, an
// unsupported starting point or an unverified optimum returns nullopt.
[[nodiscard]] std::optional<MomentRay> moment_ray(const F11Problem& problem,
                                                  const EffectorValues& allocated,
                                                  const StationValues& up, double minimum_up_n,
                                                  const MomentVector& requested_nm) noexcept;
} // namespace opentriplex
