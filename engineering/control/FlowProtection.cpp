// SPDX-License-Identifier: GPL-3.0-or-later
// 迎角与侧滑保护 / A short trend supplements the current flow angles.
// The thresholds apply only to the local six-tilt research model.
#include "wing_internal.h"

namespace wing
{
namespace
{
constexpr double minimum_speed = 25.;
constexpr double preview_s = .25;
constexpr double filter_s = .075;
constexpr double max_rate = .50;
constexpr unsigned clear_dwell = 50;
constexpr unsigned all_limits = OT_FLOW_UPPER_ALPHA | OT_FLOW_LOWER_ALPHA | OT_FLOW_BETA;

struct Boundary {
    double onset;
    double limit;
    double release;
};

// Use positive magnitudes for the lower angle and either side of beta.
constexpr Boundary upper{.185, .218, .175};
constexpr Boundary lower{.090, .120, .080};
constexpr Boundary slip{.145, .220, .130};

double trend(double rate, double current, double previous)
{
    // Limit each innovation before filtering. A discontinuity in the wind
    // estimate cannot generate a persistent unbounded angular velocity.
    const double slope = clamp((current - previous) / dt, -max_rate, max_rate);
    return mix(rate, slope, dt / (filter_s + dt));
}

void forecast(OtFlowHistory& history, const OtWingInput& input, bool fresh, OtFlowProtection& flow)
{
    if (!history.active || fresh) {
        history.alpha_rate_rad_s = history.beta_rate_rad_s = 0.;
        history.clear_samples = 0;
    } else {
        history.alpha_rate_rad_s = trend(history.alpha_rate_rad_s, input.alpha, history.alpha_rad);
        history.beta_rate_rad_s = trend(history.beta_rate_rad_s, input.beta, history.beta_rad);
    }
    history.active = 1;
    history.alpha_rad = input.alpha;
    history.beta_rad = input.beta;

    // A favorable trend cannot cancel a present excursion. With a
    // constant slope the extremum is at one of the two endpoints.
    const double alpha = input.alpha + preview_s * history.alpha_rate_rad_s;
    const double beta = input.beta + preview_s * history.beta_rate_rad_s;
    flow.min_alpha_rad = fmin(input.alpha, alpha);
    flow.max_alpha_rad = fmax(input.alpha, alpha);
    flow.max_abs_beta_rad = fmax(fabs(input.beta), fabs(beta));
}

void update_latch(OtFlowHistory& history, OtFlowProtection& flow)
{
    if (flow.max_alpha_rad >= upper.limit)
        flow.limiting |= OT_FLOW_UPPER_ALPHA;
    if (-flow.min_alpha_rad >= lower.limit)
        flow.limiting |= OT_FLOW_LOWER_ALPHA;
    if (flow.max_abs_beta_rad >= slip.limit)
        flow.limiting |= OT_FLOW_BETA;
    history.held |= flow.limiting;

    // Keep a separate recovery counter. A previous upper-angle alarm
    // must never keep commanding nose-down through a lower-angle event.
    const bool clear = flow.max_alpha_rad <= upper.release &&
                       -flow.min_alpha_rad <= lower.release &&
                       flow.max_abs_beta_rad <= slip.release;
    history.clear_samples =
        clear && history.held ? increment(history.clear_samples, clear_dwell) : 0;
    if (history.clear_samples == clear_dwell)
        history.held = history.clear_samples = 0;
    flow.history = history;
}

void margins(double pitch, OtFlowProtection& flow)
{
    const double high = ramp(flow.max_alpha_rad, upper.onset, upper.limit);
    const double low = ramp(-flow.min_alpha_rad, lower.onset, lower.limit);
    const double side = ramp(flow.max_abs_beta_rad, slip.onset, slip.limit);
    // Do not give simultaneous climb and bank demands the same margin.
    // WingLoad will further reduce the remaining bank budget for climb.
    flow.bank_fraction = 1. - fmax(fmax(high, low), side);
    flow.climb_fraction = 1. - high;

    // Shift pitch relative to the measured angle. These are trim goals.
    // The shared attitude reference still enforces its own slew bound.
    const double unload = clamp(pitch + upper.onset - flow.max_alpha_rad, -.10, .21);
    const double recover = clamp(pitch - lower.onset - flow.min_alpha_rad, -.18, .10);
    flow.pitch_ceiling_rad = clamp(mix(.21, unload, high), -.10, .21);
    flow.pitch_floor_rad = clamp(mix(-.18, recover, low), -.18, .10);
}
} // namespace

bool valid_flow(const OtFlowHistory& h)
{
    return h.active <= 1u && !(h.held & ~all_limits) && h.clear_samples < clear_dwell &&
           (h.held || !h.clear_samples) && bounded(h.alpha_rad, pi) &&
           bounded(h.beta_rad, half_pi) && bounded(h.alpha_rate_rad_s, max_rate) &&
           bounded(h.beta_rate_rad_s, max_rate) &&
           (h.active || (!h.held && h.alpha_rad == 0. && h.beta_rad == 0. &&
                         h.alpha_rate_rad_s == 0. && h.beta_rate_rad_s == 0.));
}

void protect_flow(OtWing& state, const OtWingInput& input, OtWingCommand& command, bool fresh)
{
    auto& flow = command.flow;
    flow = {.bank_fraction = 1.,
            .climb_fraction = 1.,
            .pitch_floor_rad = -.18,
            .pitch_ceiling_rad = .21};
    if (input.degraded || input.request.intent == OT_INHIBIT || input.airspeed < minimum_speed) {
        // Flow angles are poorly conditioned in hover. Reinitialise the
        // derivative on re-entry, independently of the low-speed gate.
        state.flow = {};
        return;
    }
    forecast(state.flow, input, fresh, flow);
    update_latch(state.flow, flow);
    margins(input.pitch, flow);
    if (flow.bank_fraction < 1.)
        command.flags |= OT_FLOW_CAUTION;
    if (flow.history.held)
        command.flags |= OT_FLOW_LIMIT;
}

bool valid_flow_report(const OtFlowProtection& f)
{
    const auto& h = f.history;
    if (!valid_flow(h) || (f.limiting & ~h.held) || !ok(f.bank_fraction, 0., 1.) ||
        !ok(f.climb_fraction, f.bank_fraction, 1.) || !ok(f.pitch_floor_rad, -.18, .10) ||
        !ok(f.pitch_ceiling_rad, -.10, .21) || f.pitch_floor_rad > f.pitch_ceiling_rad)
        return false;
    if (!h.active)
        return f.min_alpha_rad == 0. && f.max_alpha_rad == 0. && f.max_abs_beta_rad == 0. &&
               f.bank_fraction == 1. && f.pitch_floor_rad == -.18 && f.pitch_ceiling_rad == .21;
    const double da = h.alpha_rate_rad_s * preview_s;
    const double db = h.beta_rate_rad_s * preview_s;
    if (f.min_alpha_rad != h.alpha_rad + fmin(0., da) ||
        f.max_alpha_rad != h.alpha_rad + fmax(0., da) ||
        f.max_abs_beta_rad != fmax(fabs(h.beta_rad), fabs(h.beta_rad + db)))
        return false;
    const unsigned flags = (f.max_alpha_rad >= upper.limit ? unsigned(OT_FLOW_UPPER_ALPHA) : 0u) |
                           (-f.min_alpha_rad >= lower.limit ? unsigned(OT_FLOW_LOWER_ALPHA) : 0u) |
                           (f.max_abs_beta_rad >= slip.limit ? unsigned(OT_FLOW_BETA) : 0u);
    const double high = ramp(f.max_alpha_rad, upper.onset, upper.limit);
    const double low = ramp(-f.min_alpha_rad, lower.onset, lower.limit);
    const double side = ramp(f.max_abs_beta_rad, slip.onset, slip.limit);
    return flags == f.limiting && f.climb_fraction == 1. - high &&
           f.bank_fraction == 1. - fmax(fmax(high, low), side);
}

bool flow_pitch_matches(const OtFlowProtection& flow, double pitch)
{
    if (!bounded(pitch, .70))
        return false;
    if (!flow.history.active)
        return flow.pitch_floor_rad == -.18 && flow.pitch_ceiling_rad == .21;
    auto expected = flow;
    margins(pitch, expected);
    return flow.pitch_ceiling_rad == expected.pitch_ceiling_rad &&
           flow.pitch_floor_rad == expected.pitch_floor_rad;
}

bool flow_consistent(const OtWingCommand& command)
{
    const auto& f = command.flow;
    return valid_flow_report(f) && bool(command.flags & OT_FLOW_LIMIT) == bool(f.history.held) &&
           bool(command.flags & OT_FLOW_CAUTION) == (f.bank_fraction < 1.) &&
           command.lateral_limit <= 5. * f.bank_fraction &&
           command.load.climb_limit_mps2 <= 2. * f.climb_fraction;
}
} // namespace wing
