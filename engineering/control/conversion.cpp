// SPDX-License-Identifier: GPL-3.0-or-later
// Measured transfer of control between the rotor and wing laws. All
// thresholds are explicit hypotheses for the local six-station model.
#include "wing_internal.h"
#include "EnergyProtection.hpp"
#include "CorridorProtection.hpp"
#include "Reload.hpp"
#include "SlipDamper.hpp"
#include "AirPathPower.hpp"
#include "WindResponse.hpp"

namespace wing
{
namespace
{
constexpr unsigned acquisition = 60u, dropout = 20u, timeout = 9000u;
bool state_ok(const OtWing& s)
{
    return s.started <= 1u && s.mode <= OT_FALLBACK && s.stable <= acquisition &&
           s.elapsed <= timeout && s.poor <= dropout &&
           s.vertical <= opentriplex::rotor_takeover_samples && s.measured_reload <= 1u &&
           (!s.measured_reload || (s.mode == OT_RELOAD && s.returning)) &&
           (!s.vertical || (s.mode == OT_DECELERATE && s.returning)) && s.release_deferred <= 1u &&
           (!s.release_deferred || s.vertical == opentriplex::rotor_takeover_samples) &&
           s.returning <= 1u && s.timed_out <= 1u && s.recovery <= 200u &&
           !(s.protection &
             ~static_cast<unsigned>(OT_LOW_SPEED | OT_HIGH_ALPHA | OT_OVERSPEED | OT_SINK)) &&
           ok(s.blend, 0., 1.) && ok(s.lateral_blend, 0., s.blend) &&
           ok(s.heading_blend, 0., s.blend) && bounded(s.power_i, 30.) &&
           bounded(s.balance_i, .75) && ok(s.tas, 0., 180.) && bounded(s.accel, 8.) &&
           bounded(s.yaw_offset, .50) && valid_flow(s.flow) &&
           valid_energy_history(s.energy_guard) && valid_corridor_history(s.corridor) &&
           valid_slip_history(s.slip) && bounded(s.wind_correction_rad_s, .015) &&
           (s.wind_correction_rad_s == 0. ||
            (s.started && s.mode == OT_WING && s.wind_history.samples)) &&
           (!s.slip.started || (s.started && s.slip.frame == s.frame));
}
bool sample_ok(const OtWingInput& x)
{
    const bool power_required = !x.degraded && x.request.min_projected_support > 0. &&
                                (x.request.intent == OT_CRUISE || x.request.intent == OT_OUTBOUND);
    const auto& power = x.power_path;
    if (!opentriplex::valid_power_path(power) ||
        (power.status != OT_PATH_POWER_OFF) != power_required)
        return false;
    if (power_required) {
        const double minimum = fmax(0., x.request.min_projected_support - x.support) * x.mass * g;
        if (power.minimum_up_n != minimum ||
            (power.status != OT_PATH_POWER_NO_AXIS &&
             fabs(power.tas_mps * power.axial_fraction - x.airspeed) > 1.e-9))
            return false;
    }
    const auto& rotor = x.rotor;
    if (rotor.active > 1u ||
        (!rotor.active && x.request.min_projected_support > 0. && !x.degraded &&
         x.request.intent != OT_INHIBIT) ||
        (rotor.active &&
         (rotor.can_support > 1u || !bounded(rotor.measured_fraction, 3.) ||
          !bounded(rotor.combined_fraction, 5.) || !ok(rotor.thrust_bound_n, 1200., 42000.) ||
          !ok(rotor.tilt_ceiling, 0., half_pi) ||
          fabs(rotor.combined_fraction - (x.support + rotor.measured_fraction)) > 1.e-9)))
        return false;
    return valid_envelope(x.request.envelope) &&
           valid_corridor_request(x.request) && x.request.intent <= OT_INHIBIT &&
           x.request.heading_selected <= 1u && bounded(x.heading_rad, pi) &&
           x.request.repeated_feedback <= 1u && x.request.await_readback_pair <= 1u &&
           x.request.carried_feedback <= 1u &&
           (!x.request.carried_feedback ||
            (x.request.repeated_feedback && !x.request.await_readback_pair &&
             (x.request.intent == OT_OUTBOUND || x.request.intent == OT_CRUISE))) &&
           (!x.request.await_readback_pair || x.request.intent == OT_OUTBOUND ||
            x.request.intent == OT_CRUISE) &&
           x.request.defer_release <= 1u &&
           x.request.pair_release <= 1u &&
           (!x.request.pair_release || (x.request.repeated_feedback && !x.request.defer_release &&
                                        x.request.intent == OT_VERTICAL)) &&
           (!x.request.defer_release || x.request.intent == OT_VERTICAL) &&
           x.request.wind_blocked <= 1u && x.request.pause_transfer <= 1u &&
           (!x.request.pause_transfer || x.request.intent == OT_OUTBOUND) &&
           (!x.request.wind_blocked || x.request.intent == OT_CRUISE) &&
           valid_projected_support(x.request.min_projected_support) &&
           ok(x.request.heading_limit, 0., pi) && x.degraded <= 1u &&
           ok(x.altitude, -100., 5000.) && bounded(x.climb, 30.) && ok(x.airspeed, 0., 100.) &&
           bounded(x.alpha, pi) && bounded(x.beta, half_pi) && bounded(x.bank, .70) &&
           bounded(x.pitch, .70) && bounded(x.wind_down, 30.) && ok(x.height_sp, 0., 5000.) &&
           bounded(x.climb_sp, 4.) && bounded(x.accel_sp, 3.) && bounded(x.climb_accel_sp, .5) &&
           ok(x.density, .7, 1.5) && ok(x.mass, 1600., 3000.) && ok(x.support, -1., 2.) &&
           ok(x.tilt_min, 0., half_pi) && ok(x.tilt_max, x.tilt_min, half_pi) &&
           ok(x.tilt_command, 0., half_pi) && bounded(x.thrust_deficit, 1.e6) &&
           bounded(x.pitch_deficit, 1.e6) && x.gyro_valid <= 1u && bounded(x.body_q_rad_s, 2.) &&
           bounded(x.body_r_rad_s, 2.) && bounded(x.yaw_deficit_nm, 1.e6);
}
void release(OtWing& s)
{
    s.stable = s.poor = s.elapsed = s.vertical = s.release_deferred = 0;
    s.mode = OT_ROTOR;
    s.returning = s.timed_out = 0;
}
} // namespace

static bool coordinate(OtWing& s, const OtWingInput& x, OtWingCommand& y, AllocationHold hold,
                       bool readback_hold)
{
    // Relinquish wind-triangle heading control before bank guidance
    // when measured sideslip exceeds the range of the local model.
    const double lateral = s.blend * ramp(x.tilt_min, 1., 1.40) * ramp(x.support, .55, .80);
    const double heading = lateral * (1. - ramp(fabs(x.beta), .10, .22));
    const bool freeze = readback_hold || x.request.pause_transfer || x.request.envelope.hold ||
                        hold != AllocationHold::None;
    const double lateral_rise = freeze ? 0. : .90 * dt;
    const double heading_rise = freeze ? 0. : .65 * dt;
    s.lateral_blend = clamp(
        s.lateral_blend + clamp(lateral - s.lateral_blend, -2. * dt, lateral_rise), 0., s.blend);
    s.heading_blend = clamp(
        s.heading_blend + clamp(heading - s.heading_blend, -2. * dt, heading_rise), 0., s.blend);
    y.lateral_blend = s.lateral_blend;
    y.heading_blend = s.heading_blend;
    return reserve_turn_authority(s, x, y);
}

static bool schedule(OtWing& s, const OtWingInput& x, OtWingCommand& y, AllocationHold hold,
                     bool readback_hold)
{
    const unsigned intent = x.request.intent;
    const bool from_wing =
        (s.mode == OT_WING && !s.returning && !s.poor && !s.protection) || s.measured_reload;
    s.measured_reload = 0;
    const bool depart = intent == OT_OUTBOUND || intent == OT_CRUISE;
    predict_lift(s, x, y);
    if (x.rotor.active) {
        y.rotor = x.rotor;
        const bool sinking = x.climb < x.climb_sp - .5;
        const bool losing_support = x.rotor.combined_fraction < .90 && sinking;
        const bool below_floor = x.request.min_projected_support > 0. &&
                                 x.rotor.combined_fraction < x.request.min_projected_support;
        if (!x.rotor.can_support || losing_support || below_floor)
            y.flags |= OT_ROTOR_SHORTFALL;
    }
    const bool spread = x.tilt_max - x.tilt_min > .045;
    const bool inbound = intent == OT_INBOUND || s.returning;
    const bool lag =
        (inbound ? x.tilt_max - x.tilt_command : x.tilt_command - x.tilt_min) > .12 || spread;
    const bool incidence = x.airspeed >= 25. && (x.alpha > .220 || x.alpha < -.12);
    if (x.support < .80)
        y.flags |= OT_LOW_LIFT;
    if (y.reserve < acquisition_margin)
        y.flags |= OT_LOW_SPEED;
    if (incidence)
        y.flags |= OT_HIGH_ALPHA;
    if (lag)
        y.flags |= OT_TILT_LAG;
    const bool flow_limited = (y.flags & OT_FLOW_LIMIT) != 0u;
    const bool unsupported = hold == AllocationHold::Support || hold == AllocationHold::Moments;
    const bool unloaded =
        hold == AllocationHold::None && x.support >= .80 && x.support <= 1.22 &&
        y.reserve >= acquisition_margin && x.tilt_min >= 1.46 && !lag && fabs(x.beta) < .18 &&
        !incidence && fabs(x.climb) < 3. && x.track.ground_speed >= 30. && !flow_limited &&
        !x.request.pause_transfer && !x.request.envelope.hold &&
        !(y.flags & (OT_WIND_LIMIT | OT_OUTSIDE_PATH | OT_FRAME_GAP | OT_LIFT_FORECAST |
                     OT_ALLOCATION_LIMIT | OT_ROTOR_SHORTFALL));
    const bool weak = unsupported || x.support < .65 || y.reserve < 1.04 || x.tilt_min < 1.30 ||
                      fabs(x.beta) > .24 || incidence || spread || y.flow.limiting ||
                      (y.flags & (OT_WIND_LIMIT | OT_OUTSIDE_PATH | OT_LIFT_FORECAST |
                                  OT_ALLOCATION_LIMIT | OT_ROTOR_SHORTFALL)) != 0u;
    if (!s.returning || intent != OT_VERTICAL)
        s.vertical = s.release_deferred = 0u;
    if (x.degraded || intent == OT_INHIBIT) {
        // The independent failure/abort law owns the entire command now.
        // Never blend stale energy references back into degraded flight.
        s.mode = OT_FALLBACK;
        s.stable = s.poor = s.vertical = s.release_deferred = 0;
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
            if (!unloaded)
                s.stable = 0u;
            else if (!readback_hold)
                s.stable = increment(s.stable, acquisition);
            // Do not wait for the full outbound timeout if vertical
            // support is persistently inadequate during load transfer.
            const bool poor_flow = y.flow.limiting && x.tilt_min > .50 && x.support > .28;
            s.poor = ((y.flags & OT_ROTOR_SHORTFALL) || poor_flow || unsupported)
                         ? increment(s.poor, dropout)
                         : 0u;
            if (s.poor == dropout) {
                s.mode = OT_RELOAD;
                s.returning = 1;
                s.stable = 0;
            } else if (s.stable == acquisition) {
                s.mode = OT_WING;
                s.poor = 0;
            } else if (s.elapsed == timeout) {
                s.mode = OT_RELOAD;
                s.timed_out = s.returning = 1;
            } else if (s.mode == OT_TRANSFER)
                y.flags |= OT_WAIT_STABLE;
        }
    }
    if (s.returning && s.mode != OT_FALLBACK) {
        if (!opentriplex::update_rotor_release(x, s, y))
            return false;
        if (y.reload.flags & OT_RELOAD_RELEASE)
            release(s);
    }
    if (s.returning)
        y.flags |= OT_RETURN_LATCH;
    if (s.timed_out)
        y.flags |= OT_TIMED_OUT;
    // Handover is an authority fraction, separate from the discrete mode.
    // The previous tilt request is never a substitute for measured angles.
    const double capacity =
        ramp(y.reserve, .94, 1.24) * ramp(x.support, .60, .86) * ramp(x.tilt_min, .95, 1.46);
    const bool hold_transfer =
        (y.flags & (OT_LIFT_FORECAST | OT_ALLOCATION_LIMIT | OT_ROTOR_SHORTFALL)) != 0u;
    double goal = s.mode == OT_WING ? 1. : s.mode == OT_TRANSFER ? .60 * capacity : 0.;
    // On a planned, healthy return retain only the wing share that is
    // still credible. Neither the old timer nor rotor command angle is
    // evidence of delivered rotor lift. A protection exit never borrows
    // this gradual handover and a lost wing share cannot be re-acquired.
    if (intent == OT_INBOUND && from_wing && s.mode == OT_RELOAD && x.rotor.active &&
        !flow_limited && !incidence && !s.protection && !s.timed_out &&
        !(y.flags & (OT_FRAME_GAP | OT_ROTOR_SHORTFALL | OT_ALLOCATION_LIMIT | OT_LIFT_FORECAST)) &&
        x.airspeed <= 78. && s.blend > 0.) {
        const double unpaid = clamp(1. - x.rotor.measured_fraction, 0., 1.);
        goal = fmin(s.blend, fmin(capacity, unpaid));
        s.measured_reload = 1u;
    }
    // A reused readback cannot confirm additional wing control authority.
    // Fresh air data can still withdraw it. A signed allocation
    // residual blocks full acquisition but retains bounded transfer control
    // so a command in the corrective direction can unwind the integrators.
    if (readback_hold || hold != AllocationHold::None || x.request.pause_transfer || flow_limited ||
        x.request.envelope.hold ||
        (y.flags & (OT_LIFT_FORECAST | OT_ROTOR_SHORTFALL)) || (hold_transfer && s.mode == OT_WING))
        goal = fmin(goal, s.blend);
    s.blend = clamp(s.blend + clamp(goal - s.blend, -1.25 * dt, .75 * dt), 0., 1.);
    y.mode = s.mode;
    y.blend = s.blend;
    y.tilt_ceiling = half_pi;
    y.tilt_rate = .34;
    if (depart && s.mode != OT_FALLBACK) {
        // Do not continue increasing tilt against a lagged station.
        // Initial acceleration is possible at zero indicated airspeed.
        y.tilt_ceiling = .55 + (half_pi - .55) * ramp(y.reserve, .28, 1.04);
        if (readback_hold || hold == AllocationHold::Moments || x.request.pause_transfer || lag ||
            s.returning || flow_limited || ((incidence || hold_transfer) && x.tilt_min > .50))
            y.tilt_ceiling = fmin(y.tilt_ceiling, x.tilt_command);
        if (s.returning)
            y.tilt_ceiling = fmin(y.tilt_ceiling, 1.20);
    }
    if (x.request.envelope.active) {
        y.tilt_ceiling = fmin(y.tilt_ceiling, x.request.envelope.tilt_ceiling_rad);
        if (x.request.envelope.hold)
            y.tilt_ceiling = fmin(y.tilt_ceiling, x.tilt_command);
    }
    if (s.mode != OT_FALLBACK && x.rotor.active) {
        const double limit = (y.flags & OT_ROTOR_SHORTFALL)
                                 ? fmin(x.tilt_command, x.rotor.tilt_ceiling)
                                 : x.rotor.tilt_ceiling;
        if (limit < y.tilt_ceiling) {
            y.flags |= OT_TILT_SUPPORT_LIMIT;
            y.tilt_ceiling = limit;
        }
    }
    if (s.mode == OT_RELOAD || s.mode == OT_DECELERATE || (y.reload.flags & OT_RELOAD_RELEASE)) {
        // Returning the load to the rotors must never command more
        // forward tilt, even with a cruise trim solution in this frame.
        y.tilt_ceiling = fmin(y.tilt_ceiling, x.tilt_command);
        y.tilt_rate = opentriplex::maximum_return_tilt_rate;
    }
    return true;
}

bool advance_wing(OtWing *state, const OtWingInput *input, OtWingCommand *out, AllocationHold hold,
                  EnergyRetained *retained)
{
    if (!state || !input || !out || !state_ok(*state) || !sample_ok(*input))
        return false;
    if (hold != AllocationHold::None &&
        (input->request.min_projected_support == 0. || input->degraded || state->returning ||
         (input->request.intent != OT_OUTBOUND && input->request.intent != OT_CRUISE)))
        return false;
    OtWing s = *state;
    const OtWingInput& x = *input;
    const uint32_t elapsed = x.request.frame - s.frame;
    if (s.started && (!elapsed || elapsed >= UINT32_C(0x80000000)))
        return false;
    const bool gap = s.started && elapsed != 1u;
    OtWingCommand y{};
    if (!valid_preview(x.request) ||
        !guided_track(x.request.path, x.track, x.request.turn, y.track))
        return false;
    y.flags = y.track.flags;
    if (x.request.pause_transfer)
        y.flags |= OT_TRANSFER_PAUSED;
    if (x.request.await_readback_pair)
        y.flags |= OT_READBACK_HOLD;
    if (x.request.wind_blocked)
        y.flags |= OT_WIND_LIMIT;
    if (gap) {
        s.stable = s.poor = s.vertical = s.recovery = s.release_deferred = 0;
        s.power_i = s.balance_i = 0.;
        s.blend = 0.;
        if (s.mode == OT_TRANSFER || s.mode == OT_ACCELERATE)
            s.elapsed += elapsed - 1u < timeout - s.elapsed ? elapsed - 1u : timeout - s.elapsed;
        y.flags |= OT_FRAME_GAP;
    }
    measure_airspeed(s, x, y, !s.started || gap);
    if (!observe_wind(s.wind_history, x, gap, y.wind_response))
        return false;
    protect_flow(s, x, y, !s.started || gap);
    const bool readback_hold = !x.request.carried_feedback &&
                               (x.request.repeated_feedback || x.request.await_readback_pair) &&
                               (x.request.intent == OT_OUTBOUND || x.request.intent == OT_CRUISE);
    if (!schedule(s, x, y, hold, readback_hold))
        return false;
    if (bool(x.request.pair_release) != bool(y.reload.flags & OT_RELOAD_PAIRED) ||
        bool(x.request.defer_release) != bool(y.reload.flags & OT_RELOAD_PEER))
        return false;
    const bool was_reload = s.mode == OT_RELOAD;
    EnergyRetained baseline{};
    if (!energy(s, x, y, !s.started || gap, retained ? &baseline : nullptr))
        return false;
    if (s.mode == OT_RELOAD) {
        // A protection conflict can supersede acquisition in this frame.
        // Use the incoming authority, never the provisional increase.
        if (!was_reload && !opentriplex::update_rotor_release(x, s, y))
            return false;
        if (!s.measured_reload || s.protection)
            s.blend = y.blend = fmin(s.blend, fmax(0., state->blend - 1.25 * dt));
        if (s.protection)
            s.measured_reload = 0u;
        s.stable = 0;
        y.flags &= ~static_cast<unsigned>(OT_WAIT_STABLE);
    }
    if (!coordinate(s, x, y, hold, readback_hold))
        return false;
    s.started = 1;
    s.frame = x.request.frame;
    if (!state_ok(s) || !load_consistent(y) || !flow_consistent(y) ||
        !bounded(y.thrust_accel, 3.) || !bounded(y.vertical_accel, 2.) ||
        !bounded(y.rate_ff, .12) || !ok(y.tilt_ceiling, 0., half_pi))
        return false;
    *state = s;
    *out = y;
    if (retained)
        *retained = baseline;
    return true;
}

} // namespace wing

extern "C" bool ot_wing_step(OtWing *state, const OtWingInput *input, OtWingCommand *out)
{
    return wing::advance_wing(state, input, out, wing::AllocationHold::None);
}

extern "C" const char *ot_wing_mode(unsigned mode)
{
    constexpr const char *names[] = {"rotor",  "accelerate", "transfer", "wing",
                                     "reload", "decelerate", "fallback"};
    return mode <= OT_FALLBACK ? names[mode] : "unknown";
}
