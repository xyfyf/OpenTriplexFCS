// SPDX-License-Identifier: GPL-3.0-or-later
// Check the exact acquisition and return samples at the flight-law boundary.
#include "flight11.h"
#include "VectorDirector.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{
struct Observations {
    F11Sense sample{};
    F11Flight flight{};
    F11Target target{.speed = 60., .altitude = 12.};
    F11Law before{};

    explicit Observations(unsigned intent)
    {
        constexpr double pitch = .13;
        sample.nav.q[0] = std::cos(.5 * pitch);
        sample.nav.q[2] = std::sin(.5 * pitch);
        sample.nav.p[2] = -12.;
        sample.nav.v[0] = target.speed;
        sample.speed = target.speed * std::cos(pitch);
        sample.mass = 2400.;
        sample.density = 1.225;
        sample.wing_fraction = .93;
        flight.request = {.frame = 1234,
                          .intent = intent,
                          .path = {.kind = OT_LINE},
                          .min_projected_support = 1.};
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            // The actual thrust readback still covers the load. From the
            // last published request no legal split can cover it this frame.
            sample.feedback.tilt[i] = flight.previous.tilt[i] = 1.5;
            sample.feedback.thrust[i] = 1800.;
            flight.previous.thrust[i] = 1000.;
        }
        sample.feedback.surface[2] = sample.feedback.surface[3] = .11;
        flight.previous.surface[2] = flight.previous.surface[3] = .11;
        before.pitch_ref = pitch;
        before.speed_i = .2;
        before.height_i = .1;
        before.steps = 99;
        before.wing = {.frame = 1233,
                       .started = 1,
                       .mode = OT_TRANSFER,
                       .stable = 59,
                       .elapsed = 200,
                       .blend = .50,
                       .lateral_blend = .35,
                       .heading_blend = .25,
                       .tas = 60.};
    }

    void damaged(const F11Action& original, auto edit) const
    {
        auto copy = original;
        edit(copy);
        assert(!f11_publication_ok(&sample, &flight, &copy));
    }
};

void acquisition(unsigned intent)
{
    Observations input(intent);
    const auto& flight = input.flight;
    const auto& sample = input.sample;
    const auto& target = input.target;
    const auto& before = input.before;
    F11Action action{};

    // This exact observation satisfies the pre-allocation criteria.
    auto baseline = before;
    auto legacy = flight;
    legacy.request.min_projected_support = 0.;
    assert(f11_fly(&baseline, &sample, &target, &legacy, &action));
    assert(action.wing.mode == OT_WING && baseline.wing.stable == 60u);

    auto state = before;
    assert(f11_fly(&state, &sample, &target, &flight, &action));
    assert(f11_publication_ok(&sample, &flight, &action));
    assert(action.wing.rotor.combined_fraction > 1.);
    assert(!(action.wing.flags & OT_ROTOR_SHORTFALL));
    assert(action.wing.flags & OT_VECTOR_LIMIT);
    const auto& report = action.thrust_vector;
    assert((report.flags & OT_VECTOR_SHORT) && (report.flags & OT_VECTOR_TOTAL));
    assert(report.margin_n < 0. && report.measured_up_n > report.required_up_n);
    assert(state.wing.mode == OT_TRANSFER && action.wing.mode == OT_TRANSFER);
    assert(state.wing.stable == 0u && state.wing.poor == 1u);
    assert(state.wing.blend == before.wing.blend);
    assert(state.wing.lateral_blend == before.wing.lateral_blend);
    assert(state.wing.heading_blend == before.wing.heading_blend);
    // A rejected first allocation must leave no trace in the integrators.
    const auto decay = 1. - before.wing.blend * F11_DT / 2.;
    assert(std::abs(state.height_i - before.height_i * decay) < 1.e-12);
    assert(std::abs(state.speed_i - before.speed_i * decay) < 1.e-12);
    assert(state.steps == before.steps + 1u && state.wing.elapsed == before.wing.elapsed + 1u);
    assert(state.rate.frame == flight.request.frame && state.wing.frame == flight.request.frame);

    input.damaged(action, [](auto& a) { a.wing.flags &= ~unsigned(OT_VECTOR_LIMIT); });
    input.damaged(action, [](auto& a) { a.thrust_vector.flags ^= OT_VECTOR_SHORT; });
    input.damaged(action, [](auto& a) { a.thrust_vector.measured_up_n += 1.; });
    input.damaged(action, [](auto& a) { a.thrust_vector.allocated_along_n += 1.; });
    input.damaged(action, [](auto& a) { a.thrust_vector.allowed_up_n += 1.; });
    input.damaged(action, [](auto& a) { a.thrust_vector.proposed_tilt_rad += .01; });
    input.damaged(action, [](auto& a) { a.command.tilt[5] -= .0001; });
    input.damaged(action, [](auto& a) { a.thrust_vector.course_rad += .01; });
    assert(f11_publication_ok(&sample, &flight, &action));

    // A failed publication cannot commit even the tentative authority.
    auto invalid = flight;
    invalid.request.min_projected_support = std::numeric_limits<double>::quiet_NaN();
    assert(!f11_fly(&state, &sample, &target, &invalid, &action));
    assert(state.steps == 100u && state.wing.poor == 1u && state.wing.stable == 0u);
    assert(f11_publication_ok(&sample, &flight, &action));
}

void measured_shortfall()
{
    F11Law state{};
    F11Flight flight{.request = {.intent = OT_OUTBOUND,
                                 .path = {.kind = OT_LINE},
                                 .min_projected_support = .95}};
    F11Sense sample{.density = 1.225, .mass = 2400.};
    sample.nav.q[0] = 1.;
    sample.nav.p[2] = -12.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        sample.feedback.tilt[i] = flight.previous.tilt[i] = .03;
        flight.previous.thrust[i] = sample.mass * F11_G / 6.;
        sample.feedback.thrust[i] = .94 * flight.previous.thrust[i];
    }
    F11Action action{};
    const F11Target target{.altitude = 12.};
    assert(f11_fly(&state, &sample, &target, &flight, &action));
    assert(action.wing.flags & OT_ROTOR_SHORTFALL);
    // Consistent forces from a newly issued thrust cannot retroactively
    // clear a shortfall in the actual motor readback.
    action.tilt_ref = action.wing.tilt_ceiling = .031;
    for (auto& tilt : action.command.tilt)
        tilt = action.tilt_ref;
    assert(opentriplex::schedule_allocated_tilt(sample, flight, action));
    assert(action.thrust_vector.margin_n > 0.);
    assert(!f11_publication_ok(&sample, &flight, &action));
}

void protective_return(unsigned mode)
{
    Observations input(OT_CRUISE);
    auto state = input.before;
    state.wing.mode = mode;
    state.wing.poor = 19u;
    F11Action action{};
    assert(f11_fly(&state, &input.sample, &input.target, &input.flight, &action));
    assert(state.wing.returning && state.wing.mode == OT_RELOAD);
    assert(action.wing.flags & OT_RETURN_LATCH);
    assert(action.wing.flags & OT_WAIT_FOR_ROTORS);
    assert(action.tilt_ref <= input.flight.previous.tilt[0]);
    assert(state.wing.blend < input.before.wing.blend);
    assert(state.wing.stable == 0u && state.steps == 100u);
}
} // namespace

int main()
{
    measured_shortfall();
    for (const auto intent : {OT_OUTBOUND, OT_CRUISE})
        acquisition(intent);
    for (const auto mode : {OT_TRANSFER, OT_WING})
        protective_return(mode);
}
