// SPDX-License-Identifier: GPL-3.0-or-later
// 六台推进器与两对舵面。每列表示单位推力或单位舵角产生的力和力矩。
#include "Effectiveness.hpp"
#include "tilt_internal.h"

namespace opentriplex
{
void populate_effectors(const F11Sense& m, double qs, F11Problem& p) noexcept
{
    // Body forward/right/down. The tilts still have their measured angles
    // at this instant. A future common command is not a lever arm reading.
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double angle = m.feedback.tilt[j];
        const double forward = rm11_sin(angle), up = rm11_cos(angle);
        const double arm = station_y[j] - m.cg[1];
        p.b[0][j] = 1.;
        p.b[1][j] = -arm * up - reaction[j] * forward;
        p.b[2][j] = (station_x[j] - m.cg[0]) * up - m.cg[2] * forward;
        p.b[3][j] = -arm * forward + reaction[j] * up;
        p.hi[j] =
            m.unavailable & (1u << j) ? 0. : f11_cap_at(m.layout, m.supply_lost, j, m.winding);
    }
    // Ailerons use the difference. The tail contributes pitch through
    // the sum and yaw through the difference of the same two positions.
    p.b[1][6] = .8 * qs;
    p.b[1][7] = -.8 * qs;
    p.b[2][8] = p.b[2][9] = .308 * qs;
    p.b[3][8] = .6 * qs;
    p.b[3][9] = -.6 * qs;
    for (unsigned j = 0; j < F11_SURFACES; ++j) {
        const unsigned column = F11_STATIONS + j;
        p.lo[column] = -.6;
        p.hi[column] = .6;
        if (m.locked_surface & (1u << j))
            p.lo[column] = p.hi[column] = m.feedback.surface[j];
    }
}
} // namespace opentriplex

#if defined(OT_RATE_PID) && OT_RATE_PID
double f11_surface_priority(const F11Sense& m, const OtWingCommand& wing)
{
    constexpr unsigned blocked = OT_FLOW_LIMIT | OT_FLOW_CAUTION | OT_TILT_LAG |
                                 OT_LIFT_FORECAST | OT_ROTOR_SHORTFALL | OT_READBACK_HOLD |
                                 OT_NO_AUTHORITY | OT_RETURN_LATCH | OT_TRANSFER_PAUSED;
    if ((wing.mode != OT_TRANSFER && wing.mode != OT_WING) || (wing.flags & blocked) ||
        m.unavailable || m.jammed || m.locked_surface || m.supply_lost)
        return 0.;
    double least = F11_HALF_PI;
    for (double tilt : m.feedback.tilt)
        least = fmin(least, tilt);
    const double pressure = .5 * m.density * m.speed * m.speed;
    // The tail shares pitch and yaw. Use the least established axis.
    const double authority = fmin(wing.blend, fmin(wing.lateral_blend, wing.heading_blend));
    return authority * smooth(pressure, 400., 2000.) * smooth(least, .65, 1.46) *
           smooth(m.wing_fraction, .35, .85);
}
#endif
