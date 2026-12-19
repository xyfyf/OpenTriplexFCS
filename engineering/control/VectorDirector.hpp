// SPDX-License-Identifier: GPL-3.0-or-later
// Internal bridge. Nothing in this file owns the route clock or motor transport.
#pragma once
#include "VectorCollective.hpp"
#include "VectorSupport.hpp"
#include "ForceFeedback.hpp"

namespace opentriplex
{
[[nodiscard]] std::optional<VectorCollective>
prepare_vector_collective(const F11Sense& sample, const F11Flight& flight, double course_rad,
                          double up_mps2, double along_n, F11ForceTrial *trial = nullptr) noexcept;

// Re-evaluate the saved trial for a different winner at the same
// measurement. This changes only the four longitudinal integral states.
[[nodiscard]] bool apply_force_feedback(F11Law& state, const F11Sense& sample,
                                        const F11Actuators& previous, const F11ThrustLimits& limits,
                                        const F11Actuators& issued, OtForceReport& report) noexcept;
[[nodiscard]] bool review_force_feedback(const F11Law& state, const F11Sense& sample,
                                         const F11Actuators& previous,
                                         const F11ThrustLimits& limits, const F11Actuators& issued,
                                         double floor_fraction,
                                         const OtForceReport& report) noexcept;

// The torque solve uses actual measured axes. Choose the next common
// tilt after that solve, without changing the six thrusts or four surfaces.
[[nodiscard]] bool schedule_allocated_tilt(const F11Sense& sample, const F11Flight& flight,
                                           F11Action& action) noexcept;
[[nodiscard]] bool review_allocated_tilt(const F11Sense& sample, const F11Flight& flight,
                                         const F11Action& action) noexcept;

// Check a peer's complete command against this lane's original feedback.
[[nodiscard]] bool supports_vector(const F11Sense& sample, const OtVectorReport& own,
                                   const F11Actuators& proposal) noexcept;
} // namespace opentriplex
