// SPDX-License-Identifier: GPL-3.0-or-later
#include "RotorSupport.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
constexpr double weight = 2400. * F11_G;

F11Actuators command(double thrust, double tilt)
{
    F11Actuators result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        result.thrust[i] = thrust;
        result.tilt[i] = tilt;
    }
    return result;
}

F11Sense measured()
{
    F11Sense sample{.density = 1.225, .mass = 2400., .winding = .5};
    sample.feedback = command(weight / 6., 0.);
    sample.nav.q[0] = 1.;
    sample.nav.p[2] = -12.;
    return sample;
}

void close(double a, double b)
{
    assert(std::abs(a - b) < 1.e-10);
}

void thrust_and_attitude()
{
    auto sample = measured();
    auto last = sample.feedback;
    OtRotorSupport rotor{};
    assert(opentriplex::rotor_support(sample, last, rotor));
    close(rotor.measured_fraction, 1.);
    close(rotor.combined_fraction, 1.);
    close(rotor.thrust_bound_n, weight + 1200.);
    close(rotor.tilt_ceiling, std::acos(weight / (weight + 1200.)));
    assert(rotor.active && rotor.can_support);

    // Tilt lag on one engine and a nose-up attitude. The projection
    // uses individual measurements, independent of previous commands.
    sample.feedback.tilt[0] = .7;
    sample.wing_fraction = .2;
    sample.nav.q[0] = std::cos(.05);
    sample.nav.q[2] = std::sin(.05);
    assert(opentriplex::rotor_support(sample, last, rotor));
    close(rotor.measured_fraction, (std::cos(.6) + 5. * std::cos(.1)) / 6.);
    close(rotor.combined_fraction, .2 + rotor.measured_fraction);
    close(rotor.tilt_ceiling, .1 + std::acos(.8 * weight / (weight + 1200.)));
    const auto before = rotor;
    for (double& q : sample.nav.q)
        q = -q;
    assert(opentriplex::rotor_support(sample, last, rotor));
    close(rotor.tilt_ceiling, before.tilt_ceiling);
    close(rotor.measured_fraction, before.measured_fraction);

    sample = measured();
    sample.nav.q[0] = std::cos(.1);
    sample.nav.q[1] = std::sin(.1);
    last = command(6999., 0.);
    assert(opentriplex::rotor_support(sample, last, rotor));
    close(rotor.thrust_bound_n, 42000.);
    close(rotor.measured_fraction, std::cos(.2));
    close(rotor.tilt_ceiling, std::acos(weight / (42000. * std::cos(.2))));
}

void insufficient_and_invalid()
{
    auto sample = measured();
    OtRotorSupport report{};
    auto previous = command(10., .1);
    assert(opentriplex::rotor_support(sample, previous, report));
    assert(!report.can_support && report.tilt_ceiling == 0.);
    close(report.thrust_bound_n, 1260.);
    close(report.measured_fraction, 1.);

    auto invalid = sample;
    invalid.jammed = 1;
    assert(!opentriplex::rotor_support(invalid, previous, report));
    invalid = sample;
    invalid.feedback.thrust[5] = NAN;
    assert(!opentriplex::rotor_support(invalid, previous, report));
    invalid = sample;
    invalid.nav.q[3] = 1.;
    assert(!opentriplex::rotor_support(invalid, previous, report));
    previous.tilt[1] = .2;
    assert(!opentriplex::rotor_support(sample, previous, report));
    close(report.thrust_bound_n, 1260.);
}

void return_direction()
{
    auto sample = measured();
    sample.nav.v[0] = 62.;
    sample.speed = 62.;
    sample.wing_fraction = .99;
    sample.feedback = command(740., 1.10);
    F11Flight flight{.request = {.frame = 9, .intent = OT_INBOUND, .path = {.kind = OT_LINE}},
                     .previous = sample.feedback};
    F11Target target{.speed = 62., .altitude = 12.};
    F11Law state{};
    F11Action action{};
    assert(f11_fly(&state, &sample, &target, &flight, &action));
    assert(action.wing.mode == OT_RELOAD);
    assert(action.wing.tilt_ceiling <= 1.10 && action.tilt_ref <= 1.10);
    assert(f11_publication_ok(&sample, &flight, &action));
    auto bad = action;
    bad.wing.tilt_ceiling = 1.11;
    assert(!f11_publication_ok(&sample, &flight, &bad));
    bad = action;
    bad.wing.rotor.measured_fraction += .001;
    assert(!f11_publication_ok(&sample, &flight, &bad));
    bad = action;
    bad.wing.rotor.active = 2;
    assert(!f11_publication_ok(&sample, &flight, &bad));
}

void transfer_shortfall()
{
    auto sample = measured();
    sample.wing_fraction = .4;
    sample.feedback = command(1500., .9);
    OtWingInput input{.request = {.frame = 100, .intent = OT_OUTBOUND, .path = {.kind = OT_LINE}},
                      .track = {.vn = 50., .ground_speed = 50., .lateral_budget = 1.4},
                      .altitude = 12.,
                      .climb = -.6,
                      .airspeed = 50.,
                      .height_sp = 12.,
                      .density = sample.density,
                      .mass = sample.mass,
                      .support = sample.wing_fraction,
                      .tilt_min = .9,
                      .tilt_max = .9,
                      .tilt_command = .9};
    const auto previous = command(4000., .9);
    assert(opentriplex::rotor_support(sample, previous, input.rotor));
    assert(input.rotor.can_support && input.rotor.combined_fraction < .90);
    OtWing state{.frame = 99, .started = 1, .mode = OT_TRANSFER, .poor = 18, .tas = 50.};
    OtWingCommand result{};
    assert(ot_wing_step(&state, &input, &result));
    assert((result.flags & OT_ROTOR_SHORTFALL) && state.poor == 19 && state.mode == OT_TRANSFER);
    assert(result.tilt_ceiling <= .9);
    ++input.request.frame;
    auto recovered = state;
    input.climb = 0.;
    assert(ot_wing_step(&recovered, &input, &result));
    assert(recovered.poor == 0 && !(result.flags & OT_ROTOR_SHORTFALL));
    input.climb = -.6;
    assert(ot_wing_step(&state, &input, &result));
    assert(result.mode == OT_RELOAD && (result.flags & OT_RETURN_LATCH));
    assert(!state.timed_out && result.tilt_ceiling <= input.tilt_command);
}
} // namespace

int main()
{
    thrust_and_attitude();
    insufficient_and_invalid();
    return_direction();
    transfer_shortfall();
}
