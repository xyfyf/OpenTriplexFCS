// SPDX-License-Identifier: GPL-3.0-or-later
// 重建限幅前的爬升请求 / Independent of the force optimizer and its report.
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "ClimbReview.hpp"
#include "ClimbPower.hpp"
#include "tilt_internal.h"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
double observed_bank(const F11Sense& sample) noexcept
{
    double attitude[3]{};
    euler11(sample.nav.q, attitude);
    return attitude[0];
}

bool original_climb_matches(const F11Sense& m, const F11Law& before,
                            const EnergyReference& r) noexcept
{
    constexpr unsigned alarms = OT_LOW_SPEED | OT_HIGH_ALPHA | OT_SINK | OT_OVERSPEED;
    if ((r.measured_protection & ~alarms) || !wing::ok(r.target_tas_mps, 0., 77.) ||
        !wing::ok(r.target_height_m, 0., 80.) || !wing::bounded(r.target_climb_mps, 4.) ||
        !wing::bounded(r.requested_climb_mps, 3.5))
        return false;
    const auto& prior = before.wing;
    const bool fresh = !prior.started || prior.frame + 1u != r.frame;
    double relative[3]{}, air[3]{};
    for (unsigned i = 0; i < 3; ++i)
        relative[i] = m.nav.v[i] - m.wind[i];
    rotate11(m.nav.q, relative, true, air);
    const double alpha = rm11_atan2(air[2], fmax(1., air[0]));
    const double beta = rm11_atan2(air[1], fmax(1., rm11_hypot(air[0], air[2])));
    const double instant = m.speed / std::max(.70, std::cos(alpha) * std::cos(beta));
    const double speed =
        fresh ? instant : prior.tas + F11_DT / (.10 + F11_DT) * (instant - prior.tas);
    const double potential = F11_G * bound(r.target_height_m + m.nav.p[2], -12., 12.);
    const double kinetic = .5 * (r.target_tas_mps * r.target_tas_mps - speed * speed);
    if (potential + kinetic != r.total_error_j_kg)
        return false;

    const bool slow = r.measured_protection & (OT_LOW_SPEED | OT_HIGH_ALPHA | OT_SINK);
    const double balance = potential - (slow ? .70 : .065) * kinetic;
    const double retained = prior.started && fresh ? 0. : prior.balance_i;
    double demand = bound(r.target_climb_mps + .66 * balance / F11_G + retained, -3.5, 3.5);
    if (slow)
        demand = fmin(0., demand);
    else if (r.measured_protection & OT_OVERSPEED)
        demand = fmax(.20, demand);
    return demand == r.requested_climb_mps;
}
bool review_climb_vote(const F11Sense& m, const F11Law& state, const F11Actuators& previous,
                       const F11ThrustLimits& limits, double floor_fraction,
                       const F11ClimbConstraint& reported, const IssuedClimb& issued) noexcept
{
    const auto& local = state.force_trial.climb;
    const auto& wing_state = state.wing;
    if (reported.active != local.active || reported.tas_rate_mps2 != local.tas_rate_mps2 ||
        reported.ceiling_mps != local.ceiling_mps || !wing::bounded(issued.speed_mps, 3.5) ||
        !wing::bounded(issued.feed_mps2, .5))
        return false;
    const auto& reserve = wing_state.energy_guard;
    if (issued.supported && reserve.held &&
        (issued.feed_mps2 > 0. || issued.speed_mps > reserve.ceiling_mps))
        return false;
    const bool required = floor_fraction > 0. && wing_state.mode == OT_WING &&
                          wing_state.blend >= .90 && !wing_state.returning &&
                          !(wing_state.protection & OT_OVERSPEED);
    if (!required)
        return !local.active && local.tas_rate_mps2 == 0. && local.ceiling_mps == 0.;
    if (local.active != 1u || !reserve.active || !wing::bounded(local.tas_rate_mps2, 3.))
        return false;
    const auto path = power_path(m, previous, limits, floor_fraction);
    if (!path)
        return false;
    // Keep this lane's wind and its own kinetic reservation. Reusing the
    // winning lane's airspeed derivative can overstate a peer's ceiling.
    const auto bound = limit_climb({.path = *path,
                                    .mass_kg = m.mass,
                                    .density_kg_m3 = m.density,
                                    .bank_rad = observed_bank(m),
                                    .wind_down_mps = m.wind[2],
                                    .tas_rate_mps2 = local.tas_rate_mps2,
                                    .requested_mps = issued.speed_mps});
    if (!bound || bound->ceiling_mps != local.ceiling_mps)
        return false;
    if (!issued.supported)
        return true; // a hot third lane has no veto
    if (bound->permitted_mps != issued.speed_mps)
        return false;
    return issued.feed_mps2 <= 0. ||
           issued.speed_mps + F11_DT * issued.feed_mps2 < local.ceiling_mps;
}
} // namespace opentriplex
#endif
