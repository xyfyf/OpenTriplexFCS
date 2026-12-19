// SPDX-License-Identifier: GPL-3.0-or-later
// One-axis analytical samples. No plant, controller or time source.
#include "AttitudeProfile.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr double dt = .005;
constexpr double tol = 1.e-13;
constexpr AttitudeProfileRequest pitch{.lower_rad = -.24,
                                       .upper_rad = .24,
                                       .positive_rate_rad_s = .32,
                                       .negative_rate_rad_s = .06,
                                       .acceleration_rad_s2 = 2.};

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= tol);
}

// Independent oracle: sum each trapezoid including the last partial
// rate release instead of using the closed form under test.
double braking_distance(double speed, double step)
{
    double room = 0.;
    while (speed > 0.) {
        const double next = std::max(0., speed - step);
        room += .5 * dt * (next + speed);
        speed = next;
    }
    return room;
}

void advance(OtAttitudeProfile& x, const AttitudeProfileRequest& r)
{
    const auto old = x;
    assert(step_attitude_profile(x, r));
    assert(x.angle_rad >= r.lower_rad && x.angle_rad <= r.upper_rad);
    assert(x.rate_rad_s >= -r.negative_rate_rad_s && x.rate_rad_s <= r.positive_rate_rad_s);
    const double travel = x.angle_rad - old.angle_rad;
    assert(travel >= -r.negative_rate_rad_s * dt - tol &&
           travel <= r.positive_rate_rad_s * dt + tol);
    const double step = r.acceleration_rad_s2 * dt;
    const double room = x.rate_rad_s > 0. ? r.upper_rad - x.angle_rad : x.angle_rad - r.lower_rad;
    assert(braking_distance(std::abs(x.rate_rad_s), step) <= room + tol);
    if (r.protect) {
        assert(x.angle_rad >= std::min(r.target_rad, old.angle_rad));
        assert(x.angle_rad <= std::max(r.target_rad, old.angle_rad));
        return;
    }
    near(travel, .5 * dt * (old.rate_rad_s + x.rate_rad_s));
    assert(std::abs(x.rate_rad_s - old.rate_rad_s) <= step + tol);
    if (old.rate_rad_s * x.rate_rad_s < 0.) {
        const double until_zero = dt * old.rate_rad_s / (old.rate_rad_s - x.rate_rad_s);
        const double extreme = old.angle_rad + .5 * old.rate_rad_s * until_zero;
        assert(extreme >= r.lower_rad - tol && extreme <= r.upper_rad + tol);
    }
}

void reject(OtAttitudeProfile x, const AttitudeProfileRequest& r)
{
    const auto old = x;
    assert(!step_attitude_profile(x, r));
    assert(x.angle_rad == old.angle_rad || (std::isnan(old.angle_rad) && std::isnan(x.angle_rad)));
    assert(x.rate_rad_s == old.rate_rad_s ||
           (std::isnan(old.rate_rad_s) && std::isnan(x.rate_rad_s)));
}

void fractional_stop(double sign)
{
    auto r = pitch;
    const double step = r.acceleration_rad_s2 * dt;
    OtAttitudeProfile x{.04, sign * step};
    r.target_rad = x.angle_rad + sign * 2.5 * dt * step;
    // The stationary target is exactly three trapezoids away.
    for (double multiple : {1.5, .5, 0.}) {
        advance(x, r);
        near(x.rate_rad_s, sign * multiple * step);
    }
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == 0.);
    advance(x, r);
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == 0.);
}

void rolling_reference(double sign)
{
    auto r = pitch;
    OtAttitudeProfile x{.08, sign * .040};
    r.target_rate_rad_s = sign * .047;
    r.target_rad = x.angle_rad + .5 * dt * (x.rate_rad_s + r.target_rate_rad_s);
    advance(x, r);
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == r.target_rate_rad_s);

    // A small position lag closes without counting the feedforward twice.
    r.target_rad += r.target_rate_rad_s * dt + sign * .000002;
    advance(x, r);
    near(x.rate_rad_s, sign * (.047 + .000002 / dt));
    r.target_rad += r.target_rate_rad_s * dt;
    advance(x, r);
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == r.target_rate_rad_s);

    const double peak = sign > 0. ? r.positive_rate_rad_s : r.negative_rate_rad_s;
    x = {0., sign * (peak - .004)};
    r.target_rad = sign * .18;
    r.target_rate_rad_s = sign * .6;
    advance(x, r);
    assert(x.rate_rad_s == sign * peak);
    r.target_rad *= -1.;
    r.target_rate_rad_s = 0.;
    advance(x, r);
    near(x.rate_rad_s, sign * (peak - r.acceleration_rad_s2 * dt));
}

void boundary(double sign)
{
    auto r = pitch;
    const double edge = sign > 0. ? r.upper_rad : r.lower_rad;
    r.target_rad = edge;
    r.target_rate_rad_s = sign * .004;
    // An exact endpoint fit would leave outward motion at the hard stop.
    OtAttitudeProfile x{edge - .5 * dt * r.target_rate_rad_s, 0.};
    advance(x, r);
    near(x.rate_rad_s, sign * .002);
    advance(x, r);
    near(x.angle_rad, edge);
    near(x.rate_rad_s, 0.);

    // A tiny outward slope is still inadmissible exactly at the stop.
    x = {edge, 0.};
    r.target_rate_rad_s = sign * 1.e-13;
    advance(x, r);
    assert(x.angle_rad == edge && x.rate_rad_s == 0.);
    reject({edge, r.target_rate_rad_s}, r);

    // Check both a reversal in the middle of the frame and a rate
    // that must keep moving outward for the full braking frame.
    r.target_rad = -edge;
    r.target_rate_rad_s = 0.;
    const double step = r.acceleration_rad_s2 * dt;
    const double full = std::nextafter(step, 2. * step);
    x = {edge - sign * .5 * dt * full, sign * full};
    advance(x, r);
    near(x.angle_rad, edge);
    near(x.rate_rad_s, 0.);
    for (double speed : {.004, .01, .015, .0525, .06}) {
        x = {edge - sign * braking_distance(speed, step), sign * speed};
        advance(x, r);
        near(x.rate_rad_s, sign * (speed - step));
    }

    // .015 rad/s needs .0000625 rad sampled braking room. Its
    // continuous stopping distance is only .00005625 rad.
    x = {edge - sign * .000060, sign * .015};
    reject(x, r);
    r.protect = true;
    advance(x, r);
    assert(sign * x.rate_rad_s < 0.);
}

void protection(double sign)
{
    auto r = pitch;
    const double peak = sign > 0. ? r.positive_rate_rad_s : r.negative_rate_rad_s;
    OtAttitudeProfile x{0., -sign * .05};
    r.protect = true;
    r.target_rad = sign * .20;
    r.target_rate_rad_s = -sign * .03;
    advance(x, r);
    near(x.angle_rad, sign * dt * peak);
    near(x.rate_rad_s, sign * peak);

    // Protect on a tightened pitch limit, then release with less
    // than one full frame of travel remaining at the hard stop.
    r.target_rad = sign * .24;
    x = {r.target_rad - sign * (dt * peak + .000010), sign * .32};
    advance(x, r);
    near(x.angle_rad, r.target_rad - sign * .000010);
    r.protect = false;
    r.target_rate_rad_s = 0.;
    advance(x, r);
    advance(x, r);
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == 0.);

    r.protect = true;
    x = {r.target_rad - sign * .000010, -sign * .32};
    advance(x, r);
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == 0.);
    x.rate_rad_s = sign * .20;
    advance(x, r);
    assert(x.angle_rad == r.target_rad && x.rate_rad_s == 0.);
}

void invalid_inputs()
{
    constexpr OtAttitudeProfile initial{.11, .01};
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    for (bool protect : {false, true}) {
        auto r = pitch;
        r.protect = protect;
        for (double bad : {nan, -inf, inf}) {
            reject({bad, .01}, r);
            reject({.11, bad}, r);
            for (auto field :
                 {&AttitudeProfileRequest::target_rad, &AttitudeProfileRequest::target_rate_rad_s,
                  &AttitudeProfileRequest::lower_rad, &AttitudeProfileRequest::upper_rad,
                  &AttitudeProfileRequest::positive_rate_rad_s,
                  &AttitudeProfileRequest::negative_rate_rad_s,
                  &AttitudeProfileRequest::acceleration_rad_s2}) {
                auto corrupt = r;
                corrupt.*field = bad;
                reject(initial, corrupt);
            }
        }
        reject({-.25, .01}, r);
        for (auto field : {&AttitudeProfileRequest::positive_rate_rad_s,
                           &AttitudeProfileRequest::negative_rate_rad_s,
                           &AttitudeProfileRequest::acceleration_rad_s2}) {
            auto corrupt = r;
            corrupt.*field = 0.;
            reject(initial, corrupt);
        }
        r.target_rad = .25;
        reject(initial, r);
        r.lower_rad = r.upper_rad = r.target_rad = initial.angle_rad;
        reject(initial, r);
    }
    reject({.04, -.07}, pitch);
}
} // namespace

int main()
{
    for (double sign : {-1., 1.}) {
        fractional_stop(sign);
        rolling_reference(sign);
        boundary(sign);
        protection(sign);
    }
    invalid_inputs();
}
