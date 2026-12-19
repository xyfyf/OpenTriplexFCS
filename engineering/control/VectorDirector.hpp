// SPDX-License-Identifier: GPL-3.0-or-later
// Internal bridge. Nothing in this file owns the route clock or motor transport.
#pragma once
#include "VectorCollective.hpp"
#include "VectorSupport.hpp"

namespace opentriplex
{
[[nodiscard]] std::optional<VectorCollective>
prepare_vector_collective(const F11Sense& sample, const F11Flight& flight, double course_rad,
                          double up_mps2, double along_n) noexcept;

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
