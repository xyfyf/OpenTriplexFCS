// SPDX-License-Identifier: GPL-3.0-or-later
// Measured load sharing on the way back from wing-borne flight.
// All thresholds refer to the local six-tilt research model.
#include "Reload.hpp"
#include "MomentGuard.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double lookahead_s = 1.5;
constexpr double deceleration_mps2 = 1.2;
constexpr double support_floor = .94;
constexpr unsigned brake_guards = OT_RELOAD_NO_DATA | OT_RELOAD_SUPPORT | OT_RELOAD_TILT |
                                  OT_RELOAD_SINK | OT_RELOAD_RESIDUAL | OT_RELOAD_PROJECTED;
constexpr unsigned known = brake_guards | OT_RELOAD_OBSERVED | OT_RELOAD_REPEAT |
                           OT_RELOAD_HOVER_SAMPLE | OT_RELOAD_PEER | OT_RELOAD_RELEASE |
                           OT_RELOAD_COMMAND_LIMIT | OT_RELOAD_PAIRED;

bool valid(const ReloadSample& x) noexcept
{
    using wing::bounded;
    using wing::ok;
    const auto& rotor = x.rotor;
    if (rotor.active > 1u || rotor.can_support > 1u || !bounded(rotor.measured_fraction, 3.) ||
        !bounded(rotor.combined_fraction, 5.) ||
        (rotor.active &&
         std::abs(rotor.measured_fraction + x.wing_fraction - rotor.combined_fraction) > 1.e-9))
        return false;
    return ok(x.mass_kg, 1600., 3000.) && ok(x.density_kg_m3, .7, 1.5) && bounded(x.bank_rad, .7) &&
           ok(x.axial_mps, 0., 100.) && ok(x.horizontal_mps, 0., 170.) &&
           bounded(x.climb_mps, 30.) && ok(x.wing_fraction, -1., 2.) &&
           ok(x.min_tilt_rad, 0., wing::half_pi) &&
           ok(x.max_tilt_rad, x.min_tilt_rad, wing::half_pi) &&
           ok(x.previous_tilt_rad, 0., wing::half_pi) && bounded(x.thrust_residual_n, 1.e6) &&
           bounded(x.pitch_residual_nm, 1.e6);
}

bool empty(const OtReloadReport& r) noexcept
{
    return !r.samples && r.tilt_lag_rad == 0. && r.tilt_spread_rad == 0. &&
           r.horizontal_mps == 0. && r.climb_mps == 0. && r.future_axial_mps == 0. &&
           r.usable_wing_fraction == 0. && r.required_rotor_fraction == 0. &&
           r.rotor_fraction == 0. && r.combined_fraction == 0. &&
           r.previous_thrust_residual_n == 0. && r.previous_pitch_residual_nm == 0.;
}

bool settled(const ReloadSample& x, const OtReloadReport& r) noexcept
{
    return !(r.flags & brake_guards) && x.max_tilt_rad < .05 &&
           x.horizontal_mps <= hover_entry_speed_mps && std::abs(x.climb_mps) <= .5 &&
           std::abs(x.wing_fraction) <= .20 && r.rotor_fraction >= .85 &&
           r.combined_fraction >= support_floor && r.combined_fraction <= 1.15;
}
} // namespace

bool reload_blocks_braking(const OtReloadReport& report) noexcept
{
    return !(report.flags & OT_RELOAD_OBSERVED) || (report.flags & brake_guards);
}

bool valid_reload_report(const OtReloadReport& r) noexcept
{
    using wing::ok;
    if (!r.flags)
        return empty(r);
    if ((r.flags & ~known) ||
        bool(r.flags & OT_RELOAD_OBSERVED) == bool(r.flags & OT_RELOAD_NO_DATA) ||
        r.samples > rotor_takeover_samples || !ok(r.tilt_lag_rad, 0., wing::half_pi) ||
        !ok(r.tilt_spread_rad, 0., wing::half_pi) || !ok(r.horizontal_mps, 0., 170.) ||
        !wing::bounded(r.climb_mps, 30.) || !ok(r.future_axial_mps, 0., 100.) ||
        !ok(r.usable_wing_fraction, 0., 1.) || !wing::bounded(r.rotor_fraction, 3.) ||
        !ok(r.combined_fraction, -4., 5.) || !wing::bounded(r.previous_thrust_residual_n, 1.e6) ||
        !wing::bounded(r.previous_pitch_residual_nm, 1.e6) ||
        bool(r.flags & OT_RELOAD_RESIDUAL) != (std::abs(r.previous_thrust_residual_n) > 150. ||
                                               std::abs(r.previous_pitch_residual_nm) > 150.) ||
        r.required_rotor_fraction != std::max(0., support_floor - r.usable_wing_fraction) ||
        bool(r.flags & OT_RELOAD_TILT) != (r.tilt_lag_rad > .12 || r.tilt_spread_rad > .045) ||
        bool(r.flags & OT_RELOAD_SINK) != (r.climb_mps < -.8))
        return false;
    if (r.flags & OT_RELOAD_OBSERVED) {
        if (bool(r.flags & OT_RELOAD_PROJECTED) != (r.rotor_fraction < r.required_rotor_fraction) ||
            (r.combined_fraction < .90 && !(r.flags & OT_RELOAD_SUPPORT)))
            return false;
    } else if (r.rotor_fraction != 0. || r.combined_fraction != 0. ||
               (r.flags & (OT_RELOAD_PROJECTED | OT_RELOAD_SUPPORT)))
        return false;
    if (r.flags & OT_RELOAD_HOVER_SAMPLE) {
        if (reload_blocks_braking(r) || r.horizontal_mps > hover_entry_speed_mps ||
            std::abs(r.climb_mps) > .5 || r.rotor_fraction < .85 ||
            !ok(r.combined_fraction, support_floor, 1.15))
            return false;
    } else if (r.samples)
        return false;
    if (r.flags & OT_RELOAD_PAIRED)
        return r.samples == rotor_takeover_samples && (r.flags & OT_RELOAD_RELEASE) &&
               (r.flags & OT_RELOAD_REPEAT) &&
               !(r.flags & (OT_RELOAD_PEER | OT_RELOAD_COMMAND_LIMIT));
    if (r.flags & OT_RELOAD_COMMAND_LIMIT)
        return !r.samples && (r.flags & OT_RELOAD_HOVER_SAMPLE) &&
               !(r.flags & (OT_RELOAD_RELEASE | OT_RELOAD_PEER));
    if (r.flags & OT_RELOAD_PEER)
        return r.samples == rotor_takeover_samples &&
               !(r.flags & (OT_RELOAD_RELEASE | OT_RELOAD_REPEAT));
    if (r.flags & OT_RELOAD_RELEASE)
        return r.samples == rotor_takeover_samples &&
               !(r.flags & (OT_RELOAD_PEER | OT_RELOAD_REPEAT));
    return r.samples < rotor_takeover_samples || (r.flags & OT_RELOAD_REPEAT);
}

bool assess_reload(const ReloadSample& x, OtReloadReport& report) noexcept
{
    if (!valid(x))
        return false;
    OtReloadReport r{};
    r.tilt_lag_rad = std::max(0., x.max_tilt_rad - x.previous_tilt_rad);
    r.tilt_spread_rad = x.max_tilt_rad - x.min_tilt_rad;
    r.horizontal_mps = x.horizontal_mps;
    r.climb_mps = x.climb_mps;
    r.previous_thrust_residual_n = x.thrust_residual_n;
    r.previous_pitch_residual_nm = x.pitch_residual_nm;
    // Demand at most the smaller of actual wing contribution and the
    // available lift after 1.5 s at the largest scheduled deceleration.
    // Positive airspeed trends never count as additional reserve.
    r.future_axial_mps = std::max(0., x.axial_mps - lookahead_s * deceleration_mps2);
    const double pressure = .5 * x.density_kg_m3 * r.future_axial_mps * r.future_axial_mps;
    const double usable = pressure * wing::area * wing::cl_limit * std::cos(x.bank_rad) /
                          (x.mass_kg * wing::g * wing::lift_margin);
    r.usable_wing_fraction = std::min(usable, std::clamp(x.wing_fraction, 0., 1.));
    r.required_rotor_fraction = std::max(0., support_floor - r.usable_wing_fraction);
    if (x.rotor.active) {
        r.flags = OT_RELOAD_OBSERVED;
        r.rotor_fraction = x.rotor.measured_fraction;
        r.combined_fraction = x.rotor.combined_fraction;
        if (!x.rotor.can_support || r.combined_fraction < .90)
            r.flags |= OT_RELOAD_SUPPORT;
        if (r.rotor_fraction < r.required_rotor_fraction)
            r.flags |= OT_RELOAD_PROJECTED;
    } else
        r.flags = OT_RELOAD_NO_DATA;
    if (r.tilt_lag_rad > .12 || r.tilt_spread_rad > .045)
        r.flags |= OT_RELOAD_TILT;
    if (x.climb_mps < -.8)
        r.flags |= OT_RELOAD_SINK;
    if (std::abs(x.thrust_residual_n) > 150. || std::abs(x.pitch_residual_nm) > 150.)
        r.flags |= OT_RELOAD_RESIDUAL;
    if (x.repeated)
        r.flags |= OT_RELOAD_REPEAT;
    if (settled(x, r))
        r.flags |= OT_RELOAD_HOVER_SAMPLE;
    if (!valid_reload_report(r))
        return false;
    report = r;
    return true;
}

bool update_rotor_release(const OtWingInput& x, OtWing& state, OtWingCommand& output) noexcept
{
    OtReloadReport report{};
    if (!observe_reload(x, report))
        return false;
    unsigned samples = state.vertical;
    if (x.request.defer_release)
        report.flags |= OT_RELOAD_PEER;
    if (!(report.flags & OT_RELOAD_HOVER_SAMPLE) || x.request.intent != OT_VERTICAL ||
        state.blend > 0. || state.mode != OT_DECELERATE)
        samples = 0u;
    else if (!x.request.repeated_feedback)
        samples = wing::increment(samples, rotor_takeover_samples);
    report.samples = samples;
    if (x.request.pair_release) {
        // Two asynchronous low-rate feedback buses may alternate forever.
        // The held lane already earned its final sample on the previous
        // frame. The peer must have qualified independently in this one.
        if (!state.release_deferred || state.frame + 1u != x.request.frame ||
            !x.request.repeated_feedback || samples != rotor_takeover_samples)
            return false;
        report.flags |= OT_RELOAD_RELEASE | OT_RELOAD_PAIRED;
    } else if (samples == rotor_takeover_samples && !x.request.defer_release &&
               !x.request.repeated_feedback)
        report.flags |= OT_RELOAD_RELEASE;
    if (!valid_reload_report(report))
        return false;
    if (report.flags & OT_RELOAD_TILT)
        output.flags |= OT_TILT_LAG;
    if (reload_blocks_braking(report))
        output.flags |= OT_RELOAD_LIMITED;
    if (!(report.flags & OT_RELOAD_RELEASE))
        output.flags |= OT_WAIT_FOR_ROTORS;
    state.vertical = samples;
    state.release_deferred = x.request.defer_release;
    output.reload = report;
    return true;
}

void confirm_rotor_release(const OtWing& previous, OtWing& next, F11Action& action) noexcept
{
    auto& wing = action.wing;
    auto& report = wing.reload;
    const bool low_readback = action.thrust_vector.flags &&
                              wing.rotor.combined_fraction < action.thrust_vector.floor_fraction;
    if ((!action.limited && !moment_blocked(action) && !(wing.flags & OT_VECTOR_LIMIT) &&
         !low_readback) ||
        !report.samples)
        return;
    // Only zero-wing-authority vertical hold can accumulate samples.
    // A provisional release has exactly the same continuous control and
    // slew box as the preceding deceleration mode in this frame.
    next.vertical = next.release_deferred = report.samples = 0u;
    report.flags &= ~unsigned(OT_RELOAD_PEER);
    report.flags |= OT_RELOAD_COMMAND_LIMIT;
    if (!(report.flags & OT_RELOAD_RELEASE))
        return;
    report.flags &= ~unsigned(OT_RELOAD_RELEASE | OT_RELOAD_PAIRED);
    next.mode = wing.mode = OT_DECELERATE;
    next.returning = 1u;
    next.elapsed = previous.elapsed;
    next.timed_out = previous.timed_out;
    wing.flags |= OT_RETURN_LATCH | OT_WAIT_FOR_ROTORS;
    if (next.timed_out)
        wing.flags |= OT_TIMED_OUT;
}
} // namespace opentriplex
