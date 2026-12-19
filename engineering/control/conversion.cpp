// SPDX-License-Identifier: GPL-3.0-or-later
// Measured transfer of control between the rotor and wing laws. All
// thresholds are explicit hypotheses for the local six-station model.
#include "wing_internal.h"

namespace wing
{
namespace
{
constexpr unsigned acquisition = 60u, dropout = 20u, timeout = 9000u, grounded = 80u;
bool state_ok(const OtWing& s)
{
    return s.started <= 1u && s.mode <= OT_FALLBACK && s.stable <= acquisition &&
           s.elapsed <= timeout && s.poor <= dropout && s.vertical <= grounded &&
           s.returning <= 1u && s.timed_out <= 1u && s.recovery <= 200u &&
           !(s.protection &
             ~static_cast<unsigned>(OT_LOW_SPEED | OT_HIGH_ALPHA | OT_OVERSPEED | OT_SINK)) &&
           ok(s.blend, 0., 1.) && ok(s.lateral_blend, 0., s.blend) &&
           ok(s.heading_blend, 0., s.blend) && bounded(s.power_i, 30.) &&
           bounded(s.balance_i, .75) && ok(s.tas, 0., 180.) && bounded(s.accel, 8.) &&
           bounded(s.yaw_offset, .50);
}
bool sample_ok(const OtWingInput& x)
{
    return x.request.intent <= OT_INHIBIT && ok(x.request.heading_limit, 0., pi) &&
           x.degraded <= 1u && ok(x.altitude, -100., 5000.) && bounded(x.climb, 30.) &&
           ok(x.airspeed, 0., 100.) && bounded(x.alpha, pi) && bounded(x.beta, half_pi) &&
           bounded(x.bank, .70) && bounded(x.pitch, .70) && bounded(x.wind_down, 30.) &&
           ok(x.height_sp, 0., 5000.) && bounded(x.climb_sp, 4.) && bounded(x.accel_sp, 3.) &&
           bounded(x.climb_accel_sp, .5) && ok(x.density, .7, 1.5) && ok(x.mass, 1600., 3000.) &&
           ok(x.support, -1., 2.) && ok(x.tilt_min, 0., half_pi) &&
           ok(x.tilt_max, x.tilt_min, half_pi) && ok(x.tilt_command, 0., half_pi) &&
           bounded(x.thrust_deficit, 1.e6) && bounded(x.pitch_deficit, 1.e6);
}
void release(OtWing& s)
{
    s.stable = s.poor = s.elapsed = 0;
    s.mode = OT_ROTOR;
    s.returning = s.timed_out = 0;
}
} // namespace

static void coordinate(OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    // Relinquish wind-triangle heading control before bank guidance
    // when measured sideslip exceeds the range of the local model.
    const double lateral = s.blend * ramp(x.tilt_min, 1., 1.40) * ramp(x.support, .55, .80);
    const double heading = lateral * (1. - ramp(fabs(x.beta), .10, .22));
    s.lateral_blend =
        clamp(s.lateral_blend + clamp(lateral - s.lateral_blend, -2. * dt, .90 * dt), 0., s.blend);
    s.heading_blend =
        clamp(s.heading_blend + clamp(heading - s.heading_blend, -2. * dt, .65 * dt), 0., s.blend);
    y.lateral_blend = s.lateral_blend;
    y.heading_blend = s.heading_blend;
    // L*cos(bank) supports weight. Reserve 8 percent before spending
    // the remaining lift on centripetal acceleration.
    const double load = y.reserve / (cos(x.bank) * 1.08);
    y.lateral_limit = fmin(x.track.lateral_budget, g * sqrt(fmax(0., load * load - 1.)));
    if (y.lateral_blend > 0. && fabs(y.track.lateral) > y.lateral_limit) {
        const double scale = y.lateral_limit / fabs(y.track.lateral);
        y.track.lateral *= scale;
        y.track.bank = atan2(y.track.lateral, g);
        y.track.yaw_rate *= scale;
        y.rate_ff = clamp(y.track.yaw_rate + clamp(.18 * x.beta, -.025, .025), -.11, .11);
        y.flags |= OT_BANK_LIMIT;
        y.track.flags |= OT_BANK_LIMIT;
    }
}

void schedule(OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    const unsigned intent = x.request.intent;
    const bool depart = intent == OT_OUTBOUND || intent == OT_CRUISE;
    const double bank_cos = cos(x.bank);
    const double q_limit = .5 * x.density * area * cl_limit * bank_cos;
    // Use axial dynamic pressure for load capability. Correct the TAS
    // threshold for local incidence and slip only inside a bounded range.
    const double projection = fmax(.70, cos(x.alpha) * cos(x.beta));
    const double axial_min = sqrt(x.mass * g / q_limit);
    y.min_tas = axial_min / projection;
    y.reserve = x.airspeed * x.airspeed * q_limit / (x.mass * g);
    const bool spread = x.tilt_max - x.tilt_min > .045;
    const bool lag = x.tilt_command - x.tilt_min > .12 || spread;
    const bool incidence = x.airspeed >= 25. && (x.alpha > .220 || x.alpha < -.12);
    if (x.support < .80)
        y.flags |= OT_LOW_LIFT;
    if (y.reserve < 1.18)
        y.flags |= OT_LOW_SPEED;
    if (incidence)
        y.flags |= OT_HIGH_ALPHA;
    if (lag)
        y.flags |= OT_TILT_LAG;
    const bool unloaded = x.support >= .80 && x.support <= 1.22 && y.reserve >= 1.18 &&
                          x.tilt_min >= 1.46 && !lag && fabs(x.beta) < .18 && !incidence &&
                          fabs(x.climb) < 3. && x.track.ground_speed >= 30. &&
                          !(y.flags & (OT_WIND_LIMIT | OT_OUTSIDE_PATH | OT_FRAME_GAP));
    const bool weak = x.support < .65 || y.reserve < 1.04 || x.tilt_min < 1.30 ||
                      fabs(x.beta) > .24 || incidence || spread ||
                      (y.flags & (OT_WIND_LIMIT | OT_OUTSIDE_PATH)) != 0u;
    const bool vertical = x.tilt_max < .05 && hypot(x.track.vn, x.track.ve) < 5.;
    s.vertical = vertical ? increment(s.vertical, grounded) : 0u;
    if (x.degraded || intent == OT_INHIBIT) {
        // The independent failure/abort law owns the entire command now.
        // Never blend stale energy references back into degraded flight.
        s.mode = OT_FALLBACK;
        s.stable = s.poor = 0;
        s.returning = 1;
        s.blend = 0.;
        y.flags |= OT_NO_AUTHORITY;
    } else if (!depart || s.returning) {
        if (intent == OT_INBOUND || s.mode != OT_ROTOR)
            s.returning = 1;
        s.stable = s.poor = 0;
        if (s.returning)
            s.mode =
                x.tilt_max > .30 || x.support > .30 || s.blend > 0. ? OT_RELOAD : OT_DECELERATE;
        // Following any return or dropout an explicit hover request and
        // measured rotor-borne dwell are required to authorize a new sortie.
        if (intent == OT_VERTICAL && s.vertical == grounded && s.blend == 0.)
            release(s);
    } else {
        if (s.mode == OT_ROTOR)
            s.mode = OT_ACCELERATE;
        if (s.mode == OT_WING) {
            s.poor = weak ? increment(s.poor, dropout) : 0u;
            if (s.poor == dropout || x.support < .40 || y.reserve < .85 ||
                (y.flags & OT_FRAME_GAP)) {
                s.returning = 1;
                s.mode = OT_RELOAD;
                s.stable = 0;
            }
        } else {
            s.elapsed = increment(s.elapsed, timeout);
            s.mode = x.tilt_min > .45 && x.support > .28 && y.reserve > .55 ? OT_TRANSFER
                                                                            : OT_ACCELERATE;
            s.stable = unloaded ? increment(s.stable, acquisition) : 0u;
            if (s.stable == acquisition) {
                s.mode = OT_WING;
                s.poor = 0;
            } else if (s.elapsed == timeout) {
                s.mode = OT_RELOAD;
                s.timed_out = s.returning = 1;
            } else if (s.mode == OT_TRANSFER)
                y.flags |= OT_WAIT_STABLE;
        }
    }
    if (s.returning)
        y.flags |= OT_RETURN_LATCH;
    if (s.timed_out)
        y.flags |= OT_TIMED_OUT;
    // Handover is an authority fraction, separate from the discrete mode.
    // The previous tilt request is never a substitute for measured angles.
    const double capacity =
        ramp(y.reserve, .94, 1.24) * ramp(x.support, .60, .86) * ramp(x.tilt_min, .95, 1.46);
    const double goal = s.mode == OT_WING ? 1. : s.mode == OT_TRANSFER ? .60 * capacity : 0.;
    s.blend = clamp(s.blend + clamp(goal - s.blend, -1.25 * dt, .75 * dt), 0., 1.);
    y.mode = s.mode;
    y.blend = s.blend;
    y.tilt_ceiling = half_pi;
    y.tilt_rate = .34;
    if (depart && s.mode != OT_FALLBACK) {
        // Do not continue increasing tilt against a lagged station.
        // Initial acceleration is possible at zero indicated airspeed.
        y.tilt_ceiling = .55 + (half_pi - .55) * ramp(y.reserve, .28, 1.04);
        if (lag || s.returning || (incidence && x.tilt_min > .50))
            y.tilt_ceiling = fmin(y.tilt_ceiling, x.tilt_command);
        if (s.returning)
            y.tilt_ceiling = fmin(y.tilt_ceiling, 1.20);
    }
    if (s.mode == OT_RELOAD)
        y.tilt_rate = .30;
}

} // namespace wing

extern "C" bool ot_wing_step(OtWing *state, const OtWingInput *input, OtWingCommand *out)
{
    using namespace wing;
    if (!state || !input || !out || !state_ok(*state) || !sample_ok(*input))
        return false;
    OtWing s = *state;
    const OtWingInput& x = *input;
    const uint32_t elapsed = x.request.frame - s.frame;
    if (s.started && (!elapsed || elapsed >= UINT32_C(0x80000000)))
        return false;
    const bool gap = s.started && elapsed != 1u;
    OtWingCommand y{};
    if (!ot_track(&x.request.path, &x.track, &y.track))
        return false;
    y.flags = y.track.flags;
    if (gap) {
        s.stable = s.poor = s.vertical = s.recovery = 0;
        s.power_i = s.balance_i = 0.;
        s.blend = 0.;
        if (s.mode == OT_TRANSFER || s.mode == OT_ACCELERATE)
            s.elapsed += elapsed - 1u < timeout - s.elapsed ? elapsed - 1u : timeout - s.elapsed;
        y.flags |= OT_FRAME_GAP;
    }
    schedule(s, x, y);
    energy(s, x, y, !s.started || gap);
    if (s.mode == OT_RELOAD) {
        // A protection conflict can supersede acquisition in this frame.
        // Use the incoming authority, never the provisional increase.
        s.blend = y.blend = fmin(s.blend, fmax(0., state->blend - 1.25 * dt));
        s.stable = 0;
        y.flags &= ~static_cast<unsigned>(OT_WAIT_STABLE);
    }
    coordinate(s, x, y);
    s.started = 1;
    s.frame = x.request.frame;
    if (!state_ok(s) || !bounded(y.thrust_accel, 3.) || !bounded(y.vertical_accel, 2.) ||
        !bounded(y.rate_ff, .12) || !ok(y.tilt_ceiling, 0., half_pi))
        return false;
    *state = s;
    *out = y;
    return true;
}

extern "C" const char *ot_wing_mode(unsigned mode)
{
    constexpr const char *names[] = {"rotor",  "accelerate", "transfer", "wing",
                                     "reload", "decelerate", "fallback"};
    return mode <= OT_FALLBACK ? names[mode] : "unknown";
}
