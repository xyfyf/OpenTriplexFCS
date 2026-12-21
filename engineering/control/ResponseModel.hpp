// SPDX-License-Identifier: GPL-3.0-or-later
// Internal geometry and physical reconstruction for the research preview.
#pragma once
#include "DynamicRecovery.hpp"
#include "../../runtime/src/ResponseAllocation.hpp"

namespace opentriplex::dynamic
{
[[nodiscard]] double relieve_pitch(const ResponseProblem& p, double *position, double *error) noexcept;
[[nodiscard]] double brake_pitch(const ResponseProblem& p, const F11Sense& m, double tau,
                                  double *position, double *error) noexcept;
[[nodiscard]] bool axes_valid(Configuration type, const F11Actuators& a) noexcept;
[[nodiscard]] bool populate(Configuration type, const F11Sense& m, const Wrench& demand,
                            const F11Actuators& predicted, ResponseProblem& p) noexcept;
[[nodiscard]] Wrench residual(Configuration type, const F11Sense& m, const Wrench& demand,
                               const F11Actuators& actual) noexcept;
[[nodiscard]] double support(const F11Sense& m, const F11Actuators& predicted) noexcept;
[[nodiscard]] double steady_ceiling(const F11Sense& m, const F11Actuators& held,
                                    const F11ThrustLimits& limits) noexcept;
[[nodiscard]] double surface_command(double measured, double desired, double lower,
                                      double upper, double tau) noexcept;
} // namespace opentriplex::dynamic
