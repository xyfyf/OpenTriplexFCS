// SPDX-License-Identifier: GPL-3.0-or-later
// The allocator and the capability check must refer to the same frozen aircraft.
#pragma once
#include "flight11.h"

namespace opentriplex
{
// Fill the four effectiveness rows and hardware travel bounds in an empty problem.
// Design targets, preferences and publication slew limits belong to the caller.
void populate_effectors(const F11Sense& sample, double pressure_area_n,
                        F11Problem& problem) noexcept;
} // namespace opentriplex
