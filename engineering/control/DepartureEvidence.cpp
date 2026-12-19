// SPDX-License-Identifier: GPL-3.0-or-later
// 交接证据 / One physical sample, one committed lane and one thrust bound.
#include "Departure.hpp"
#include "RotorSupport.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>

namespace opentriplex
{
bool wing_ready(unsigned mode, unsigned flags, double energy, double bank, double heading) noexcept
{
    constexpr unsigned blocked = OT_LOW_LIFT | OT_LOW_SPEED | OT_HIGH_ALPHA | OT_TILT_LAG |
                                 OT_OVERSPEED | OT_WIND_LIMIT | OT_NO_AUTHORITY | OT_FRAME_GAP |
                                 OT_SINK | OT_RETURN_LATCH | OT_OUTSIDE_PATH | OT_LIFT_FORECAST |
                                 OT_ALLOCATION_LIMIT | OT_ROTOR_SHORTFALL | OT_FLOW_LIMIT |
                                 OT_TRANSFER_PAUSED | OT_ENERGY_DEFICIT | OT_VECTOR_LIMIT;
    return mode == OT_WING && !(flags & blocked) && energy >= .90 && energy <= 1. && bank >= .90 &&
           bank <= energy && heading >= .90 && heading <= energy;
}

bool departure_evidence(const F11Sense& sample, const F11Actuators& previous, const F11Law& lane,
                        const F11ThrustLimits& limits, uint32_t frame,
                        OtLaunchEvidence& out) noexcept
{
    OtRotorSupport rotor{};
    if (!rotor_support(sample, previous, rotor, limits) ||
        !(sample.speed >= 0. && sample.speed <= 100.) || !(std::abs(sample.nav.v[2]) <= 30.))
        return false;
    const auto& wing = lane.wing;
    const auto pair =
        std::minmax_element(std::begin(sample.feedback.tilt), std::end(sample.feedback.tilt));
    const double least = *pair.first, greatest = *pair.second;
    const double spread = greatest - least;
    const double lag = std::max(0., previous.tilt[0] - least);

    // Roll and heading authority are separately blended. Do not
    // declare the first line acquired from an energy blend alone.
    const bool tracking = wing.started && wing.frame + 1u == frame && wing.mode == OT_WING &&
                          !wing.poor && !wing.protection && !wing.returning && !wing.flow.held &&
                          !wing.energy_guard.held && wing.blend >= .90 &&
                          wing.lateral_blend >= .90 && wing.heading_blend >= .90 && least >= 1.46 &&
                          sample.wing_fraction >= .80 && sample.wing_fraction <= 1.22;
    bool limited = lane.moment_hold != 0u;
    for (unsigned axis = 0; axis < 4; ++axis) {
        const double residual = lane.residual[axis];
        if (!std::isfinite(residual))
            return false;
        limited |= std::abs(residual) > (axis == 3 ? 50. : 150.);
    }
    out = {.frame = frame,
           .valid = 1u,
           .can_support = rotor.can_support,
           .wing_established = tracking ? 1u : 0u,
           .allocation_limited = limited ? 1u : 0u,
           .climb_mps = -sample.nav.v[2],
           .combined_fraction = rotor.combined_fraction,
           .tilt_lag_rad = lag,
           .tilt_spread_rad = spread,
           .axial_mps = sample.speed};
    return true;
}
} // namespace opentriplex
