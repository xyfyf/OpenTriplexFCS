// SPDX-License-Identifier: GPL-3.0-or-later
// Per-lane managed wind correction. The caller owns the nominal route.
#pragma once
#include "modes.h"

namespace wing
{
// Called only on a cruise straight or terminal orbit. An active reference
// shares the speed axis with selected modes, including on interruption.
bool wind_reference(OtModeState& next, const OtModeInput& input, const OtTrack& nominal,
                    OtSetpoint& target, OtModeReport& report);

// Check the selected solution against the original wind observation and
// the published reference. This does not validate the wind observation.
bool valid_wind_report(const OtWindReport& wind, double north_mps, double east_mps, double down_mps,
                       double climb_mps, double reference_mps, unsigned protection);
} // namespace wing
