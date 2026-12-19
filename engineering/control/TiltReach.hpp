// SPDX-License-Identifier: GPL-3.0-or-later
// 六站异步倾转时的向上分力下界 / Lower bound during asynchronous tilt.
#pragma once
#include "FlightInputs.hpp"
#include <optional>

namespace opentriplex
{
struct TiltReach {
    double previous_up_n{}, proposed_up_n{}, allowed_up_n{}, allowed_tilt_rad{};
    bool feasible{}; // the returned angle meets the required upward force
    bool limited{};  // the forward command was reduced, possibly to a hold
};

// Hold attitude and this frame's allocated station thrusts fixed. Each
// station may be anywhere between its measured tilt and the common command.
// The signed bound is conditional on these assumptions. It cannot establish
// actual motor delivery or cover tilt overshoot. Reverse travel is unchanged.
// Invalid inputs return nullopt. An unattainable request returns a report
// with feasible == false and never commands an unrequested reversal.
[[nodiscard]] std::optional<TiltReach>
solve_tilt_reach(const Attitude& attitude, const StationValues& measured_tilt_rad,
                 const StationValues& allocated_thrust_n, double previous_tilt_rad,
                 double proposed_tilt_rad, double required_up_n) noexcept;
} // namespace opentriplex
