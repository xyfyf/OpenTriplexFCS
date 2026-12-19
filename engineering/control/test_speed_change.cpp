// SPDX-License-Identifier: GPL-3.0-or-later
// Algebraic checks of the three possible segments. No time stepping.
#include "SpeedChange.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
using namespace opentriplex;

void near(double value, double expected)
{
    assert(std::abs(value - expected) < 1.e-9);
}

SpeedChange check(double start, double a, double goal)
{
    const auto profile = speed_change(start, a, goal);
    assert(profile);
    const auto& p = *profile;
    const double r = p.ramp_s, s = p.steady_s, d = p.release_s;
    const double b = p.switch_acceleration_mps2;
    assert(r >= 0. && s >= 0. && d >= 0.);
    assert(p.peak_acceleration_mps2 <= 1.2);
    near(p.peak_acceleration_mps2, std::max(std::abs(a), std::abs(b)));
    near(std::abs(b - a), .6 * r);
    near(std::abs(b), .6 * d);
    if (s > 0.)
        near(std::abs(b), 1.2);
    near(p.duration_s, r + s + d);
    near(start + .5 * (a + b) * r + b * s + .5 * b * d, goal);

    // Independent distance check by integration by parts:
    // integral(v dt) = v_final*T - integral(t*a dt).
    const double rise_moment = r * r * (a + 2. * b) / 6.;
    const double steady_moment = b * s * (r + .5 * s);
    const double fall_moment = .5 * b * d * (r + s + d / 3.);
    near(p.distance_m, goal * p.duration_s - rise_moment - steady_moment - fall_moment);
    assert(p.peak_mps >= std::max(start, goal) && p.peak_mps <= 150.);
    assert(p.minimum_mps <= std::min(start, goal) && p.minimum_mps >= 0.);
    assert(p.distance_m >= p.minimum_mps * p.duration_s - 1.e-9);
    assert(p.distance_m <= p.peak_mps * p.duration_s + 1.e-9);
    return p;
}

void symmetric_profiles()
{
    for (double v : {0., 60., 150.}) {
        const auto hold = check(v, 0., v);
        assert(hold.duration_s == 0. && hold.distance_m == 0.);
        assert(hold.minimum_mps == v && hold.peak_mps == v);
    }
    for (double hand : {-1., 1.}) {
        const auto triangle = check(60., 0., 60. + hand * .6);
        near(triangle.duration_s, 2.);
        near(triangle.distance_m, 120. + hand * .6);
        near(triangle.switch_acceleration_mps2, hand * .6);
        assert(triangle.steady_s == 0.);

        const auto boundary = check(60., 0., 60. + hand * 2.4);
        near(boundary.duration_s, 4.);
        near(boundary.steady_s, 0.);
        near(boundary.peak_acceleration_mps2, 1.2);

        const auto plateau = check(60., 0., 60. + hand * 6.);
        near(plateau.ramp_s, 2.);
        near(plateau.steady_s, 3.);
        near(plateau.release_s, 2.);
        near(plateau.distance_m, 7. * (60. + hand * 3.));
    }
    near(check(150., 0., 0.).distance_m, 9525.);
    near(check(0., 0., 150.).distance_m, 9525.);
}

void moving_initial_condition()
{
    for (double hand : {-1., 1.}) {
        // Exactly enough speed change to release the current acceleration.
        const auto release = check(60., hand * .6, 60. + hand * .3);
        near(release.duration_s, 1.);
        near(release.distance_m, 60. + hand * .2);
        assert(release.ramp_s == 0. && release.steady_s == 0.);

        const auto saturated = check(60., hand * 1.2, 60. + hand * 4.8);
        near(saturated.ramp_s, 0.);
        near(saturated.steady_s, 3.);
        near(saturated.distance_m, 300. + hand * 14.2);

        const auto aligned = check(60., hand * .6, 60. + hand * 4.5);
        const auto opposing = check(60., -hand * .6, 60. + hand * 4.5);
        near(aligned.ramp_s, 1.);
        near(opposing.ramp_s, 3.);
        near(aligned.steady_s, 2.);
        near(opposing.steady_s, 2.);
        near(aligned.distance_m, 300. + hand * 12.8);
        near(opposing.distance_m, 420. + hand * 12.4);
        near(hand > 0. ? opposing.minimum_mps : opposing.peak_mps, 60. - hand * .3);
    }
}

void unavoidable_overshoot()
{
    for (double hand : {-1., 1.}) {
        const auto p = check(60., hand * 1.2, 60. + hand * .6);
        near(p.switch_acceleration_mps2, -hand * .6);
        near(p.peak_acceleration_mps2, 1.2); // The initial value dominates.
        near(p.ramp_s, 3.);
        near(p.release_s, 1.);
        near(p.distance_m, 240. + hand * 3.4);
        near(hand > 0. ? p.peak_mps : p.minimum_mps, 60. + hand * 1.2);

        // An unchanged target does not imply zero travel if acceleration
        // still has to be removed and the acquired speed recovered.
        const auto recover = check(60., hand * .6, 60.);
        near(recover.duration_s, 1. + std::sqrt(2.));
        near(recover.distance_m, 60. * recover.duration_s + hand * (.2 + .15 * std::sqrt(2.)));
    }

    // On either side of the pure release there is a different first jerk.
    const auto shortfall = check(60., .6, std::nextafter(60.3, 60.));
    const auto excess = check(60., .6, std::nextafter(60.3, 61.));
    assert(shortfall.switch_acceleration_mps2 < 0. && shortfall.ramp_s > 1.);
    assert(excess.switch_acceleration_mps2 > 0. && excess.ramp_s > 0.);
}

void domain()
{
    near(check(1.2, -1.2, 0.).distance_m, .8);
    near(check(148.8, 1.2, 150.).distance_m, 299.2);
    near(check(0., 1.2, 0.).peak_mps, 1.2);
    near(check(150., -1.2, 150.).minimum_mps, 148.8);
    assert(!speed_change(1.199, -1.2, 40.));
    assert(!speed_change(148.801, 1.2, 60.));
    assert(!speed_change(0., -.001, 0.));
    assert(!speed_change(150., .001, 150.));
    assert(!speed_change(-.01, 0., 1.));
    assert(!speed_change(150.01, 0., 1.));
    assert(!speed_change(1., 0., -.01));
    assert(!speed_change(1., 0., 150.01));
    assert(!speed_change(1., -1.21, 0.));
    assert(!speed_change(1., 1.21, 3.));
    assert(!speed_change(NAN, 0., 60.));
    assert(!speed_change(60., NAN, 60.));
    assert(!speed_change(60., 0., INFINITY));
}
} // namespace

int main()
{
    symmetric_profiles();
    moving_initial_condition();
    unavoidable_overshoot();
    domain();
}
