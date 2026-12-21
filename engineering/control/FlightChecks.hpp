// SPDX-License-Identifier: GPL-3.0-or-later
// Internal checks shared by the normal and single-fault controllers.
#pragma once
#include "flight11.h"

namespace opentriplex::pilot
{
[[nodiscard]] bool usable_measurement(const F11Sense *sample) noexcept;
}

[[nodiscard]] double f11_surface_priority(const F11Sense& m, const OtWingCommand& wing);
