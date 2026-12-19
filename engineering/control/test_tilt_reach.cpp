// SPDX-License-Identifier: GPL-3.0-or-later
// Independent fixed-angle force checks. No vehicle or actuator model.
#include "TiltReach.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;

StationValues uniform(double value)
{
    StationValues stations{};
    stations.fill(value);
    return stations;
}

Attitude pitch(double radians)
{
    return {std::cos(.5 * radians), 0., std::sin(.5 * radians), 0.};
}

void close_n(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-8);
}

void asynchronous_stations()
{
    // Three stations already point forward, the other three still point
    // up. Neither endpoint's total force captures the mixed worst case.
    const StationValues measured{0., F11_HALF_PI, 0., F11_HALF_PI, 0., F11_HALF_PI};
    const StationValues thrust{500., 1000., 1500., 2000., 2500., 3000.};
    const auto x = solve_tilt_reach({}, measured, thrust, 0., F11_HALF_PI * 2. / 3., 3150.);
    assert(x && x->limited && x->feasible);
    close_n(x->previous_up_n, 4500.);
    close_n(x->proposed_up_n, 2250.);
    close_n(x->allowed_up_n, 3150.);
    assert(x->allowed_up_n >= 3150. && std::abs(x->allowed_tilt_rad - std::acos(.7)) < 1.e-12);

    // At the solution the first two stations are measurement-limited.
    // 1000 * (.4 + .6 + 4 * .7) = 3800 N.
    const StationValues staggered{std::acos(.4), std::acos(.6), std::acos(.8), 0., 0., 0.};
    const auto y = solve_tilt_reach({}, staggered, uniform(1000.), 0., std::acos(.5), 3800.);
    assert(y && y->limited && y->feasible);
    close_n(y->previous_up_n, 4800.);
    close_n(y->proposed_up_n, 2900.);
    close_n(y->allowed_up_n, 3800.);
    assert(y->allowed_up_n >= 3800. && std::abs(y->allowed_tilt_rad - std::acos(.7)) < 1.e-12);
}

void crossing_the_peak()
{
    // At positive pitch the allowable interval can lie strictly between
    // two unsupported endpoints. Choose the later of the two roots.
    const auto attitude = pitch(.4);
    const auto measured = uniform(.4), thrust = uniform(1000.);
    const double required = 6000. * std::cos(.23);
    const auto x = solve_tilt_reach(attitude, measured, thrust, .05, .9, required);
    assert(x && x->limited && x->feasible);
    assert(x->previous_up_n < required && x->proposed_up_n < required);
    assert(std::abs(x->allowed_tilt_rad - .63) < 1.e-12 && x->allowed_up_n >= required);
    close_n(x->allowed_up_n, required);

    const auto peak = solve_tilt_reach(attitude, measured, thrust, .05, .9, 7000.);
    assert(peak && peak->limited && !peak->feasible);
    assert(std::abs(peak->allowed_tilt_rad - .4) < 1.e-12);
    close_n(peak->allowed_up_n, 6000.);

    // Even a shortfall must not turn a beneficial advance into a hold.
    const auto rising = solve_tilt_reach(attitude, measured, thrust, .05, .15, 7000.);
    assert(rising && !rising->limited && !rising->feasible);
    assert(rising->allowed_tilt_rad == .15 && rising->allowed_up_n > rising->previous_up_n);
    const auto falling = solve_tilt_reach(attitude, measured, thrust, .5, .9, 7000.);
    assert(falling && falling->limited && !falling->feasible);
    assert(falling->allowed_tilt_rad == .5 && falling->allowed_up_n == falling->previous_up_n);

    // Lag creates a plateau. An impossible target must not move a command
    // already attaining the best lower bound.
    const auto flat = solve_tilt_reach(attitude, uniform(0.), thrust, .10, 1., 7000.);
    assert(flat && flat->limited && !flat->feasible);
    assert(flat->allowed_tilt_rad == .10 && flat->allowed_up_n == flat->previous_up_n);
}

void downward_and_reverse()
{
    const auto attitude = pitch(-.25);
    const auto thrust = uniform(1000.);
    const auto x = solve_tilt_reach(attitude, uniform(0.), thrust, .1, F11_HALF_PI, 0.);
    assert(x && x->limited && x->feasible && x->allowed_up_n >= 0.);
    close_n(x->proposed_up_n, -6000. * std::sin(.25));
    assert(std::abs(x->allowed_tilt_rad - (F11_HALF_PI - .25)) < 1.e-12);

    // A measured downward force remains in the bound as a negative term.
    const StationValues measured{F11_HALF_PI, 0., 0., 0., 0., 0.};
    const auto mixed = solve_tilt_reach(attitude, measured, thrust, .1, .2, 0.);
    assert(mixed && !mixed->limited && mixed->feasible && mixed->allowed_tilt_rad == .2);
    close_n(mixed->allowed_up_n, 5000. * std::cos(.45) - 1000. * std::sin(.25));

    for (double proposed : {.3, .7}) {
        const auto kept =
            solve_tilt_reach(attitude, uniform(F11_HALF_PI), thrust, .7, proposed, 0.);
        assert(kept && !kept->limited && !kept->feasible);
        assert(kept->allowed_tilt_rad == proposed && kept->allowed_up_n == kept->proposed_up_n);
        assert(kept->allowed_up_n < 0.);
    }
}

void projection_and_bounds()
{
    // A combined rotation, with forward and up projections .48 and .36.
    // Equivalent signed and slightly scaled quaternions give the same force.
    for (double k : {1., -1., .99998, 1.00002}) {
        const Attitude q{.8 * k, .4 * k, .4 * k, .2 * k};
        const auto x = solve_tilt_reach(q, uniform(std::atan2(.48, .36)), uniform(1000.), 0.,
                                        F11_HALF_PI, 2700.);
        assert(x && !x->limited && x->feasible && x->allowed_tilt_rad == F11_HALF_PI);
        close_n(x->previous_up_n, 2160.);
        close_n(x->proposed_up_n, 2880.);
        assert(x->allowed_up_n == x->proposed_up_n);
    }
    const auto dry = solve_tilt_reach({}, {}, {}, 0., F11_HALF_PI, 0.);
    assert(dry && dry->feasible && !dry->limited && dry->allowed_up_n == 0.);
    const auto empty = solve_tilt_reach({}, {}, {}, .1, .2, 1.);
    assert(empty && !empty->feasible && empty->limited && empty->allowed_tilt_rad == .1);
    const auto full = solve_tilt_reach({}, {}, uniform(7000.), 0., F11_HALF_PI, 100000.);
    assert(full && !full->feasible && full->limited && full->allowed_up_n == 42000.);
    const auto exact = solve_tilt_reach({}, {}, uniform(7000.), 0., .01, 42000.);
    assert(exact && exact->feasible && exact->limited && exact->allowed_tilt_rad == 0.);

    // At a measurement-limited maximum there is still room to advance.
    // A zero-thrust station facing straight up must not pin the command.
    const StationValues thrust{0., 1000., 1000., 1000., 1000., 1000.};
    const StationValues delayed{0., .4, .4, .4, .4, .4};
    const auto capped = solve_tilt_reach({}, delayed, thrust, 0., .7, 0.);
    assert(capped);
    const auto edge = solve_tilt_reach({}, delayed, thrust, 0., .7, capped->previous_up_n);
    assert(edge && edge->feasible && edge->limited &&
           std::abs(edge->allowed_tilt_rad - .4) < 1.e-12);
}

void invalid_inputs()
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    for (const auto& q : {Attitude{.999}, Attitude{1.001}, Attitude{1., nan}, Attitude{0., 1.},
                          Attitude{.5, .5, .5, .5}})
        assert(!solve_tilt_reach(q, {}, {}, .1, .2, 0.));
    for (double angle : {-.001, F11_HALF_PI + .001, inf, nan}) {
        StationValues measured{};
        measured.back() = angle;
        assert(!solve_tilt_reach({}, measured, {}, .1, .2, 0.));
        assert(!solve_tilt_reach({}, {}, {}, angle, .2, 0.));
        assert(!solve_tilt_reach({}, {}, {}, .1, angle, 0.));
    }
    for (double thrust : {-1., 7000.1, inf, nan}) {
        StationValues allocated{};
        allocated.back() = thrust;
        assert(!solve_tilt_reach({}, {}, allocated, .1, .2, 0.));
    }
    for (double required : {-1., 100000.1, inf, nan})
        assert(!solve_tilt_reach({}, {}, {}, .1, .2, required));
}
} // namespace

int main()
{
    asynchronous_stations();
    crossing_the_peak();
    downward_and_reverse();
    projection_and_bounds();
    invalid_inputs();
}
