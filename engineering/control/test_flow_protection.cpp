// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed observations at the angle and authority boundaries.
#include "FlightController.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
constexpr OtWingInput input()
{
    return {.request = {.frame = 101, .intent = OT_CRUISE, .path = {.kind = OT_LINE}},
            .track = {.east = 20., .vn = 62., .ground_speed = 62., .lateral_budget = 1.4},
            .altitude = 18.,
            .airspeed = 62.,
            .alpha = .12,
            .pitch = .12,
            .height_sp = 19.,
            .density = 1.225,
            .mass = 2400.,
            .support = .96,
            .tilt_min = 1.50,
            .tilt_max = 1.50,
            .tilt_command = 1.51};
}

constexpr OtWing established()
{
    return {.frame = 100,
            .started = 1,
            .mode = OT_WING,
            .stable = 60,
            .blend = 1.,
            .lateral_blend = 1.,
            .heading_blend = 1.,
            .tas = 62.};
}

OtWingCommand advance(OtWing& state, OtWingInput& sample)
{
    OtWingCommand result{};
    assert(ot_wing_step(&state, &sample, &result));
    assert(result.flow.history.held == state.flow.held);
    ++sample.request.frame;
    return result;
}

void current_and_predicted()
{
    auto sample = input();
    auto state = established();
    const auto clean = advance(state, sample);
    assert(!clean.flow.limiting && clean.flow.bank_fraction == 1.);
    assert(clean.flow.history.active && clean.flow.history.alpha_rate_rad_s == 0.);
    assert(clean.lateral_limit == 1.4 && clean.load.climb_limit_mps2 > 0.);

    sample.alpha = .195;
    const auto caution = advance(state, sample);
    assert((caution.flags & OT_FLOW_CAUTION) && !(caution.flags & OT_FLOW_LIMIT));
    assert(caution.flow.history.alpha_rate_rad_s > 0. && caution.flow.max_alpha_rad > sample.alpha);
    assert(caution.lateral_limit > 0. && caution.lateral_limit < clean.lateral_limit);
    assert(caution.load.climb_limit_mps2 < clean.load.climb_limit_mps2);
    sample.alpha = .210;
    const auto high = advance(state, sample);
    assert(high.flow.limiting == OT_FLOW_UPPER_ALPHA && high.flow.max_alpha_rad > .218);
    assert(high.flags & OT_FLOW_LIMIT);
    assert(high.flags & OT_HIGH_ALPHA);
    assert(high.flow.min_alpha_rad == sample.alpha && high.tilt_ceiling <= sample.tilt_command);
    assert(high.track.lateral == 0. && high.lateral_limit == 0. && high.roll_rate_ff == 0.);
    assert(high.vertical_accel <= 0. && high.load.climb_limit_mps2 == 0.);
    assert(high.pitch_upper < sample.pitch);

    // A favorable derivative may not erase a current angle excursion.
    sample.alpha = .222;
    state.flow.alpha_rate_rad_s = -.5;
    const auto falling = advance(state, sample);
    assert(falling.flow.history.alpha_rate_rad_s < 0.);
    assert(falling.flow.max_alpha_rad == sample.alpha &&
           falling.flow.limiting == OT_FLOW_UPPER_ALPHA);
    sample.alpha = -.13;
    sample.pitch = -.08;
    const auto low = advance(state, sample);
    assert(low.flow.limiting == OT_FLOW_LOWER_ALPHA && low.flow.pitch_floor_rad > sample.pitch);
    assert(low.flow.pitch_ceiling_rad == .21 && low.flow.climb_fraction == 1.);
}

void sideslip_and_recovery()
{
    for (double sign : {-1., 1.}) {
        auto sample = input();
        sample.beta = sign * .23;
        auto state = established();
        const auto side = advance(state, sample);
        assert(side.flow.limiting == OT_FLOW_BETA && side.flow.bank_fraction == 0.);
        assert(side.flow.climb_fraction == 1. && side.track.lateral == 0.);
        assert(state.poor == 1u && side.tilt_ceiling <= sample.tilt_command);
        sample.beta = 0.;
        const auto held = advance(state, sample);
        assert(!held.flow.limiting && (held.flags & OT_FLOW_LIMIT) && state.poor == 0u);
        assert(held.flow.history.clear_samples == 1u);
        sample.request.frame++;
        const auto gap = advance(state, sample);
        assert(gap.flags & OT_FRAME_GAP);
        assert(gap.flow.history.clear_samples == 1 && gap.flow.history.beta_rate_rad_s == 0.);
        state.flow.clear_samples = 49;
        const auto released = advance(state, sample);
        assert(!(released.flags & OT_FLOW_LIMIT) && !released.flow.history.held);
    }
}

void transfer()
{
    auto sample = input();
    auto state = established();
    state.mode = OT_TRANSFER;
    state.stable = 59;
    state.blend = state.lateral_blend = state.heading_blend = .4;
    sample.alpha = .225;
    const auto blocked = advance(state, sample);
    assert(blocked.mode == OT_TRANSFER && state.stable == 0 && blocked.blend <= .4);
    assert(state.poor == 1 && blocked.tilt_ceiling <= sample.tilt_command);
    state.poor = 19;
    const auto returning = advance(state, sample);
    assert(returning.mode == OT_RELOAD && (returning.flags & OT_RETURN_LATCH));
    sample.airspeed = 24.99;
    const auto slow = advance(state, sample);
    assert(!slow.flow.history.active && slow.flow.bank_fraction == 1.);
    assert(slow.flow.pitch_floor_rad == -.18 && slow.flow.pitch_ceiling_rad == .21);

    state = established();
    sample = input();
    state.flow.held = 8;
    OtWingCommand result{.mode = OT_FALLBACK};
    assert(!ot_wing_step(&state, &sample, &result));
    state.flow = {.active = 1, .alpha_rate_rad_s = std::numeric_limits<double>::infinity()};
    assert(!ot_wing_step(&state, &sample, &result));
    assert(state.frame == 100 && result.mode == OT_FALLBACK);
}

void publication()
{
    constexpr double pitch = .13;
    F11Sense measure{.speed = 60. * std::cos(pitch),
                     .density = 1.225,
                     .mass = 2400.,
                     .wing_fraction = .98,
                     .winding = .5};
    measure.nav.q[0] = std::cos(.5 * pitch);
    measure.nav.q[2] = std::sin(.5 * pitch);
    measure.nav.v[0] = 60.;
    measure.nav.p[2] = -12.;
    for (unsigned i = 0; i < 6; ++i) {
        measure.feedback.thrust[i] = 740.;
        measure.feedback.tilt[i] = F11_HALF_PI;
    }
    measure.feedback.surface[2] = measure.feedback.surface[3] = .11;
    const F11Flight flight{.request = {.intent = OT_CRUISE, .path = {.kind = OT_LINE}},
                           .previous = measure.feedback};
    F11Law state{.pitch_ref = pitch};
    F11Action result{};
    const F11Target target{.speed = 60., .altitude = 12.};
    assert(f11_fly(&state, &measure, &target, &flight, &result));
    assert(f11_publication_ok(&measure, &flight, &result));
    const auto good = result;
    result.wing.flow.max_alpha_rad += .001;
    assert(!f11_publication_ok(&measure, &flight, &result));
    result = good;
    result.wing.flow.history.alpha_rad = result.wing.flow.min_alpha_rad =
        result.wing.flow.max_alpha_rad = .09;
    assert(!f11_publication_ok(&measure, &flight, &result));
    result = good;
    result.wing.flags |= OT_FLOW_LIMIT;
    assert(!f11_publication_ok(&measure, &flight, &result));
    constexpr double incidence = .225;
    measure.nav.q[0] = std::cos(.5 * incidence);
    measure.nav.q[2] = std::sin(.5 * incidence);
    measure.speed = 60. * std::cos(incidence);
    state = {.pitch_ref = incidence};
    assert(f11_fly(&state, &measure, &target, &flight, &result));
    assert(f11_publication_ok(&measure, &flight, &result));
    assert(std::abs(result.wing.flow.pitch_ceiling_rad - .185) < 1.e-9);
    // Mutate the limit and its consumer together. Only the independent
    // check against the measured pitch can detect this substitution.
    result.wing.pitch_upper = result.wing.flow.pitch_ceiling_rad = .21;
    assert(!f11_publication_ok(&measure, &flight, &result));
}
} // namespace

int main()
{
    current_and_predicted();
    sideslip_and_recovery();
    transfer();
    publication();
}
