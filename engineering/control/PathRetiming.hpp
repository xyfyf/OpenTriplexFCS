// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "VerticalPath.hpp"

namespace wing
{
// Evaluate only geometric profiles. Selected altitude, vertical speed,
// rotor procedures and a braking tangent have their own rate histories.
bool has_profile(const OtSetpoint& point) noexcept;
bool profile_at(const OtSetpoint& point, double speed, double acceleration,
                opentriplex::VerticalPathReport& out) noexcept;
bool matches_profile(const OtSetpoint& point) noexcept;
bool speed_admissible(const OtSetpoint& point, double goal, double max_acceleration) noexcept;
bool retime(OtSetpoint& point) noexcept;
opentriplex::VerticalPathReport published_profile(const OtSetpoint& point, unsigned axes) noexcept;
} // namespace wing
