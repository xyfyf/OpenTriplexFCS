// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "tilt11.h"

// Synthetic comparison with unchanged airframe and inertia, different
// propulsion layout. Fixed axes cannot accept a tilt motion or tilt jam.
[[nodiscard]] bool lift_cruise_step(F11Plant& plant, const F11World& world,
                                    const F11Actuators& command, unsigned substeps);
