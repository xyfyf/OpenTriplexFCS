// SPDX-License-Identifier: GPL-3.0-or-later
// Constant inputs and closed-form horizontal velocity derivatives.
#include "WindKinematics.hpp"
#include "wing_internal.h"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>

namespace
{
using namespace opentriplex;
constexpr double pi = std::numbers::pi;

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= 1.e-12);
}

WindKinematics checked(const WindMotion& x)
{
    const auto y = wind_kinematics(x);
    assert(y);
    const OtTrackSample track{
        .vn = x.ground_n_mps, .ve = x.ground_e_mps, .wind_n = x.wind_n_mps, .wind_e = x.wind_e_mps};
    const double base = wing::coordinated_yaw_rate(track, x.lateral_mps2, x.longitudinal_mps2);
    assert(y->base_yaw_rad_s == base);
    assert(std::abs(y->yaw_correction_rad_s) <= .015 && std::abs(y->yaw_rate_rad_s) <= .09);
    near(y->base_yaw_rad_s + y->yaw_correction_rad_s, y->yaw_rate_rad_s);
    return *y;
}

void body_axis()
{
    WindMotion x{.wind_rate_mps2 = {2., -3., 4.}, .ground_n_mps = 60.};
    near(checked(x).axial_rate_mps2, -2.);
    x.heading_rad = .5 * pi;
    near(checked(x).axial_rate_mps2, 3.);
    for (double roll : {-.70, 0., .70}) {
        for (double sign : {-1., 1.}) {
            // The down component enters with a plus sign for positive pitch.
            x.heading_rad = 0.;
            x.bank_rad = roll;
            x.pitch_rad = sign * pi / 6.;
            x.wind_rate_mps2 = {2., -3., 4.};
            near(checked(x).axial_rate_mps2, 2. * sign - std::sqrt(3.));
            x.wind_rate_mps2 = {0., 0., 4.};
            const auto vertical = checked(x);
            near(vertical.axial_rate_mps2, 2. * sign);
            assert(vertical.yaw_correction_rad_s == 0.);
        }
    }
}

void measured_track()
{
    WindMotion x{.heading_rad = -.7,
                 .wind_n_mps = 6.,
                 .wind_e_mps = -8.,
                 .ground_n_mps = 36.,
                 .ground_e_mps = 48.,
                 .lateral_mps2 = 1.4,
                 .longitudinal_mps2 = -.3};
    // Air velocity is (30,56). Forward and right ground axes are
    // (.6,.8), (-.8,.6), so ground acceleration is (-1.3,.6).
    const auto still = checked(x);
    assert(still.axial_rate_mps2 == 0. && still.yaw_correction_rad_s == 0.);
    assert(still.yaw_rate_rad_s == still.base_yaw_rad_s);
    near(still.yaw_rate_rad_s, (30. * .6 + 56. * 1.3) / 4036.);
    x.wind_rate_mps2 = {.125, .25, -2.};
    const auto gust = checked(x);
    near(gust.yaw_rate_rad_s, (30. * .35 + 56. * 1.425) / 4036.);
    x.heading_rad = 1.1;
    const auto crab = checked(x);
    assert(gust.yaw_rate_rad_s == crab.yaw_rate_rad_s);
    assert(gust.axial_rate_mps2 != crab.axial_rate_mps2);

    // Equal ground and wind accelerations leave a fixed air vector.
    x.lateral_mps2 = .35;
    x.longitudinal_mps2 = .2;
    x.wind_rate_mps2 = {-.16, .37, 0.};
    near(checked(x).yaw_rate_rad_s, 0.);
}

void limits()
{
    for (double sign : {-1., 1.}) {
        WindMotion x{.wind_e_mps = sign * 10.,
                     .ground_n_mps = 20.,
                     .lateral_mps2 = sign * 2.5,
                     .longitudinal_mps2 = 2.};
        x.wind_rate_mps2[1] = sign * .5;
        auto y = checked(x);
        // Raw rates .14 and .12 both saturate. Adding a wind term to
        // an already clipped base would incorrectly reduce the command.
        near(y.base_yaw_rad_s, sign * .09);
        near(y.yaw_correction_rad_s, 0.);
        x.wind_rate_mps2[1] = sign * 1.5;
        y = checked(x);
        near(y.yaw_correction_rad_s, -sign * .01);
        near(y.yaw_rate_rad_s, sign * .08);
        x.wind_rate_mps2[1] = sign * 10.;
        y = checked(x);
        near(y.yaw_correction_rad_s, -sign * .015);
        near(y.yaw_rate_rad_s, sign * .075);
        x.wind_e_mps = 0.;
        x.lateral_mps2 = sign * 1.7;
        x.wind_rate_mps2[1] = -sign * 10.;
        y = checked(x);
        near(y.base_yaw_rad_s, sign * .085);
        near(y.yaw_rate_rad_s, sign * .09);
        near(y.yaw_correction_rad_s, sign * .005);
    }
}

void low_speed()
{
    WindMotion x{.wind_rate_mps2 = {2., -1., 0.}, .wind_n_mps = -20., .lateral_mps2 = .5};
    const auto stopped = [&] {
        const auto y = checked(x);
        assert(y.base_yaw_rad_s == 0. && y.yaw_correction_rad_s == 0. && y.yaw_rate_rad_s == 0.);
        near(y.axial_rate_mps2, -2.);
    };
    stopped();
    x.ground_n_mps = 1.;
    stopped();
    x.ground_n_mps = 10.;
    x.wind_n_mps = 10.;
    stopped();
    x.wind_n_mps = 11.;
    x.wind_e_mps = -8.;
    stopped();
    x.ground_n_mps = 3.;
    x.wind_n_mps = .5;
    x.wind_e_mps = 0.;
    // Both confidence ramps are at their midpoint. The denominator is
    // bounded by the reference 15 m/s floor, including for the wind term.
    const auto y = checked(x);
    near(y.base_yaw_rad_s, .25 * 2.5 * .5 / 225.);
    near(y.yaw_correction_rad_s, .25 * 2.5 / 225.);
}

void rotation()
{
    const WindMotion original{.wind_rate_mps2 = {.4, -.35, 1.1},
                              .bank_rad = -.3,
                              .pitch_rad = .17,
                              .heading_rad = 2.81,
                              .wind_n_mps = -6.,
                              .wind_e_mps = 9.,
                              .ground_n_mps = -48.,
                              .ground_e_mps = 36.,
                              .lateral_mps2 = 2.2,
                              .longitudinal_mps2 = -1.};
    const auto base = checked(original);
    assert(std::abs(base.yaw_correction_rad_s) > .0001);
    for (double angle : {-pi, -.5 * pi, -.7, .6, .5 * pi, pi}) {
        const auto rotate = [angle](double& n, double& e) {
            const double before = n;
            n = before * std::cos(angle) - e * std::sin(angle);
            e = before * std::sin(angle) + e * std::cos(angle);
        };
        auto x = original;
        rotate(x.ground_n_mps, x.ground_e_mps);
        rotate(x.wind_n_mps, x.wind_e_mps);
        rotate(x.wind_rate_mps2[0], x.wind_rate_mps2[1]);
        x.heading_rad = std::remainder(x.heading_rad + angle, 2. * pi);
        const auto y = checked(x);
        near(y.axial_rate_mps2, base.axial_rate_mps2);
        near(y.base_yaw_rad_s, base.base_yaw_rad_s);
        near(y.yaw_correction_rad_s, base.yaw_correction_rad_s);
        near(y.yaw_rate_rad_s, base.yaw_rate_rad_s);
    }
}

void domain()
{
    const auto boundary = [](double WindMotion::*field, double limit) {
        for (double sign : {-1., 1.}) {
            WindMotion x{};
            x.*field = sign * limit;
            checked(x);
            x.*field = sign * std::nextafter(limit, 200.);
            assert(!wind_kinematics(x));
            x.*field = sign * std::numeric_limits<double>::infinity();
            assert(!wind_kinematics(x));
            x.*field = std::numeric_limits<double>::quiet_NaN();
            assert(!wind_kinematics(x));
        }
    };
    boundary(&WindMotion::bank_rad, .70);
    boundary(&WindMotion::pitch_rad, .70);
    boundary(&WindMotion::heading_rad, pi);
    boundary(&WindMotion::wind_n_mps, 30.);
    boundary(&WindMotion::wind_e_mps, 30.);
    boundary(&WindMotion::ground_n_mps, 120.);
    boundary(&WindMotion::ground_e_mps, 120.);
    boundary(&WindMotion::lateral_mps2, 5.);
    boundary(&WindMotion::longitudinal_mps2, 3.);
    for (unsigned i = 0; i < 3u; ++i) {
        WindMotion x{.wind_rate_mps2 = {10., -10., 10.}};
        checked(x);
        for (double bad :
             {std::nextafter(10., 11.), -10.01, std::numeric_limits<double>::infinity(),
              std::numeric_limits<double>::quiet_NaN()}) {
            x.wind_rate_mps2[i] = bad;
            assert(!wind_kinematics(x));
        }
    }
}
} // namespace

int main()
{
    body_axis();
    measured_track();
    limits();
    low_speed();
    rotation();
    domain();
}
