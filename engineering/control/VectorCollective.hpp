// SPDX-License-Identifier: GPL-3.0-or-later
// 从航迹方向和当地垂直需求求总推力，保留现有的四轴力矩分配器。
#pragma once
#include "PropulsionAxes.hpp"

namespace opentriplex
{
struct CollectiveRequest {
    Attitude attitude{};
    StationValues measured_tilt_rad{}, measured_thrust_n{}, previous_thrust_n{};
    std::optional<ThrustLimits> limits{};
    double course_rad{}, up_n{}, along_n{}, minimum_up_n{};
};

struct VectorCollective {
    double demand_n{};    // axial sum before slew and electrical limits
    double reachable_n{}; // nearest sum in the one-frame movement box
    double minimum_supported_n{}, maximum_supported_n{}; // valid only when floor_possible
    double forward_weight{};
    double axis_up{}, axis_along{};
    StationValues preferred_n{}; // preference only, never an actuator publication
    ResolvedForce preferred_force{};
    bool floor_possible{};   // a single-axis test at the reachable total
    bool support_priority{}; // minimum up changed the sum or the preferred split
};

// Weighted least squares on the measured thrust axes. The preferred
// split is available before solving moments. An allocator must still
// enforce the command bounds, torque, power and post-allocation checks.
[[nodiscard]] std::optional<VectorCollective>
vector_collective(const CollectiveRequest& request) noexcept;
} // namespace opentriplex
