// SPDX-License-Identifier: GPL-3.0-or-later
// Independent algebraic checkpoints. No time stepping or aircraft model.
#include "RollBudget.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>

using namespace opentriplex;

namespace
{
constexpr double g = 9.80665;
constexpr TrackCaptureInput straight{30., 60., 4., 0., 1., 40., .5};

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= 1.e-9);
}

RollBudget check(const TrackCaptureInput& x, const RollBudgetInput& r = {})
{
    const auto result = assess_roll_budget(x, r);
    const auto& y = result.capture;
    assert(y.status != CaptureStatus::Invalid);
    assert(std::abs(y.edge_sign) == 1.);
    assert(y.restricted() == (y.flags != 0u));
    assert(result.reverse_s >= 0. && result.establish_s >= 0.);
    assert(result.reverse_s + result.establish_s <= 30. + 1.e-12);
    assert(result.outward_mps2 >= 0. && result.drift_mps >= 0.);
    assert(result.delay_m >= 0. && result.roll_m >= 0.);
    assert(y.response_m >= 0. && y.response_m <= capture_distance_cap_m);
    assert(result.wind_projection >= 0. && result.wind_projection <= 1.);
    assert(y.stopping_m >= 0. && y.stopping_m <= capture_distance_cap_m);
    assert(y.required_mps2 >= 0. && y.required_mps2 <= capture_accel_cap_mps2);
    assert(std::isfinite(y.max_closing_mps) && y.max_closing_mps >= 0.);
    assert(std::abs(y.lateral_mps2) <= x.lateral_limit_mps2);
    assert(std::abs(std::atan2(y.lateral_mps2, r.vertical_mps2)) <= .24 + 1.e-12);
    near(y.response_m, result.delay_m + result.roll_m);
    near(y.margin_m, x.half_width_m - y.edge_sign * x.error_m - y.response_m - y.stopping_m);
    if (!y.restricted()) {
        assert(y.margin_m >= -1.e-12);
        near(y.lateral_mps2 * result.wind_projection, y.turn_mps2 + y.correction_mps2);
    }
    return result;
}

void compare_legacy()
{
    // The original test just fits 2 m of delay and 8 m of braking.
    const auto old = assess_track_capture(straight);
    assert(!old.restricted() && old.margin_m == 0.);
    const auto flat = check(straight);
    const double establish = std::atan2(1., g) / .30;
    const double projection = 60. / std::hypot(60., 4.);
    near(flat.reverse_s, 0.);
    near(flat.establish_s, establish);
    near(flat.delay_m, 2.);
    near(flat.roll_m, 4. * establish);
    near(flat.capture.stopping_m, 8. / projection);
    assert(flat.capture.has(CaptureLimit::InsufficientRoom));
    assert(flat.capture.max_closing_mps < old.max_closing_mps);
    const auto inward = check(straight, {.bank_rad = -std::atan2(1., g)});
    const auto outward = check(straight, {.bank_rad = .10});
    near(inward.reverse_s + inward.establish_s, 0.);
    near(inward.capture.response_m, old.response_m);
    assert(inward.capture.margin_m > flat.capture.margin_m);
    assert(outward.capture.margin_m < flat.capture.margin_m);
    const auto slower = check(straight, {.bank_rad = .10, .roll_rate_rad_s = .15});
    near(slower.reverse_s, 2. * outward.reverse_s);
    near(slower.establish_s, 2. * outward.establish_s);
    assert(slower.capture.margin_m < outward.capture.margin_m);
}

void from_rest()
{
    for (double side : {-1., 1.}) {
        const TrackCaptureInput x{33. * side, 60., 0., 0., 1.4, 35., 1.5};
        const auto y = check(x, {.bank_rad = .12 * side});
        const double t = .12 / .30;
        const double acquire = std::atan2(1.4, g) / .30;
        const double a = g * std::tan(.12);
        const double delay_speed = a * 1.5;
        const double speed = delay_speed + a * t - .5 * g * .30 * t * t;
        near(y.capture.edge_sign, side);
        near(y.reverse_s, t);
        near(y.establish_s, acquire);
        near(y.outward_mps2, a);
        near(y.delay_m, .5 * a * 1.5 * 1.5);
        near(y.roll_m,
             delay_speed * t + .5 * a * t * t - g * .30 * t * t * t / 6. + speed * acquire);
        near(y.drift_mps, speed);
        near(y.capture.stopping_m, speed * speed / 2.8);
        near(y.capture.outward_mps, 0.);
        assert(y.capture.has(CaptureLimit::Response));
        near(y.capture.lateral_mps2, -side * 1.4);

        auto inside = x;
        inside.error_m = 0.;
        const auto guarded = check(inside, {.bank_rad = .12 * side});
        const double v = guarded.capture.max_closing_mps;
        const double full_speed = v + guarded.drift_mps;
        near(v * (x.response_s + t + acquire) + guarded.capture.response_m +
                 full_speed * full_speed / 2.8,
             x.half_width_m);
    }
}

void both_edges()
{
    TrackCaptureInput x{30., 60., -.1, 0., 1.4, 35., 1.5};
    const auto before = assess_track_capture(x);
    assert(before.edge_sign == -1. && before.status == CaptureStatus::Recovering);
    const auto near_edge = check(x, {.bank_rad = .15});
    assert(near_edge.capture.edge_sign == 1. && near_edge.drift_mps > 0.);
    assert(near_edge.capture.restricted() && near_edge.capture.lateral_mps2 < 0.);
    x.across_mps = -4.;
    const auto returning = check(x, {.bank_rad = .15});
    assert(returning.capture.edge_sign == -1.);
    assert(returning.capture.status == CaptureStatus::Recovering);
    near(returning.drift_mps, 4.);
    x.across_mps = -14.;
    const auto opposite = check(x, {.bank_rad = -.15});
    assert(opposite.capture.edge_sign == -1. && opposite.capture.restricted());
    assert(opposite.capture.lateral_mps2 > 0.);
    x.error_m = 1.;
    x.across_mps = .1;
    const auto reversing = check(x, {.bank_rad = -.7});
    assert(reversing.capture.edge_sign == -1. && reversing.capture.restricted());
    near(reversing.capture.outward_mps, .1);
}

void first_crossing()
{
    for (const double side : {-1., 1.}) {
        TrackCaptureInput x{34.95 * side, 60., 4. * side, 0., 1.4, 35., 1.5};
        const RollBudgetInput bank{.bank_rad = -.70 * side};
        // Both stops appear impossible. At 4 m/s only 5 cm remain,
        // even though the adverse bank on the other side predicts
        // a much larger eventual miss. Retain the first correction.
        const auto first = check(x, bank);
        assert(first.capture.has(CaptureLimit::InsufficientRoom));
        assert(first.capture.edge_sign == side);
        near(first.capture.lateral_mps2, -side * 1.4);
        // At 0.5 m/s that same bank can stop the current motion within
        // 2 cm. The opposite crossing is now the actionable threat.
        x.across_mps = .5 * side;
        const auto other = check(x, bank);
        assert(other.capture.edge_sign == -side);
        near(other.capture.lateral_mps2, side * 1.4);

        // A zero software delay cannot make the bank change instantly.
        x.half_width_m = 5.;
        x.error_m = 4.95 * side;
        x.across_mps = 2. * side;
        x.response_s = 0.;
        assert(check(x, bank).capture.edge_sign == side);
        x.error_m = 5.01 * side;
        x.across_mps = .01 * side;
        const auto outside = check(x, bank);
        assert(outside.capture.has(CaptureLimit::Outside));
        assert(outside.capture.edge_sign == side);
    }
}

void observation_axes()
{
    const auto quarter = roll_observation(.5 * std::numbers::pi, .1, g, 4., 3.);
    near(quarter.wind_along_mps, 3.);
    near(quarter.wind_across_mps, -4.);
    const auto diagonal = roll_observation(.25 * std::numbers::pi, 0., g, 30., 30.);
    near(diagonal.wind_along_mps, std::hypot(30., 30.));
    assert(assess_roll_budget(straight, diagonal).capture.status != CaptureStatus::Invalid);
    for (const auto& bad :
         {roll_observation(0., 0., g, 30.1, 0.), roll_observation(0., 0., g, 0., -30.1),
          roll_observation(std::numbers::pi + .01, 0., g, 0., 0.),
          roll_observation(std::numeric_limits<double>::infinity(), 0., g, 0., 0.)})
        assert(assess_roll_budget(straight, bad).capture.status == CaptureStatus::Invalid);
}

void curved_track()
{
    for (double hand : {-1., 1.}) {
        // At the actual offset the 1000 m arc has a local radius of
        // 900 m. 30² / 900 = 1 m/s². Matched bank produces zero drift.
        TrackCaptureInput x{100. * hand, 30., 0., hand / 1000., 2., 150., .5};
        const double matched = hand * std::atan2(1., g);
        const auto trim = check(x, {.bank_rad = matched});
        near(trim.capture.turn_mps2, hand);
        assert(trim.capture.status == CaptureStatus::Clear);
        near(trim.outward_mps2, 0.);
        near(trim.reverse_s, 0.);
        near(trim.capture.response_m, 0.);
        near(trim.capture.stopping_m, 0.);
        const auto unbanked = check(x);
        near(unbanked.capture.edge_sign, -hand);
        near(unbanked.outward_mps2, 1.);
        near(unbanked.reverse_s, std::abs(matched) / .30);
        near(unbanked.capture.available_mps2, 1.);
        const auto overbanked = check(x, {.bank_rad = hand * .16});
        near(overbanked.capture.edge_sign, hand);
        near(overbanked.outward_mps2, g * std::tan(.16) - 1.);
        near(overbanked.reverse_s, (.16 - std::abs(matched)) / .30);
        near(overbanked.capture.available_mps2, 3.);

        const double projected = 30. / std::hypot(30., 8.);
        const auto wind_trim = check(
            x, {.bank_rad = hand * std::atan2(1., g * projected), .wind_across_mps = hand * 8.});
        assert(wind_trim.capture.status == CaptureStatus::Clear);
        near(wind_trim.capture.response_m, 0.);
    }
}

void wind_and_climb()
{
    const auto calm = check(straight);
    const auto wind = check(straight, {.wind_across_mps = 10.});
    near(wind.wind_projection, 60. / std::hypot(60., 10.));
    near(wind.delay_m, calm.delay_m);
    near(wind.roll_m, calm.roll_m);
    near(wind.drift_mps, 4.);
    near(wind.capture.stopping_m, 8. / wind.wind_projection);
    const auto cross = check(straight, {.wind_across_mps = -10.});
    near(cross.wind_projection, 60. / std::hypot(60., 14.));
    assert(cross.capture.margin_m < wind.capture.margin_m);
    const auto headwind = check(straight, {.wind_along_mps = -10., .wind_across_mps = 10.});
    assert(headwind.wind_projection > wind.wind_projection);
    const auto climb = check(straight, {.bank_rad = .10, .vertical_mps2 = g + 2.});
    const auto level = check(straight, {.bank_rad = .10});
    assert(climb.outward_mps2 > level.outward_mps2);
    assert(climb.establish_s < level.establish_s);

    auto crab = RollBudgetInput{.wind_across_mps = 60. * std::tan(.34)};
    assert(check(straight, crab).wind_projection > 0.);
    crab.wind_across_mps += .001;
    const auto lost = check(straight, crab);
    assert(lost.capture.has(CaptureLimit::NoAuthority));
    assert(lost.capture.has(CaptureLimit::Capped));
    near(lost.capture.max_closing_mps, 0.);
    auto tail = straight;
    tail.along_mps = 20.;
    assert(check(tail, {.wind_along_mps = 15.01}).capture.has(CaptureLimit::NonForward));
    assert(check(tail, {.wind_along_mps = 20.}).capture.has(CaptureLimit::NoAuthority));
}

void limits()
{
    // A 5-12-13 air triangle and an established correcting bank give
    // exactly 1 m/s² projected braking, 2.5 m delay and 12.5 m travel.
    TrackCaptureInput x{0., 12., 5., 0., 13. / 12., 15., .5};
    const RollBudgetInput inside{.bank_rad = -std::atan2(x.lateral_limit_mps2, g)};
    const auto at = check(x, inside);
    near(at.capture.margin_m, 0.);
    near(at.capture.max_closing_mps, 5.);
    assert(!at.capture.restricted());
    x.half_width_m = std::nextafter(15., 0.);
    assert(check(x, inside).capture.has(CaptureLimit::InsufficientRoom));
    x = straight;
    x.lateral_limit_mps2 = 0.;
    const auto none = check(x);
    assert(none.capture.has(CaptureLimit::NoAuthority));
    near(none.capture.stopping_m, capture_distance_cap_m);
    x.lateral_limit_mps2 = 5.;
    near(check(x).capture.available_mps2, g * std::tan(.24) * 60. / std::hypot(60., 4.));
    x = straight;
    x.error_m = x.half_width_m;
    x.across_mps = 0.;
    assert(check(x).capture.status == CaptureStatus::Clear);
    x.error_m += .01;
    assert(check(x).capture.has(CaptureLimit::Outside));
    for (double rate : {0., 1.e-300}) {
        const auto stalled = check(straight, {.bank_rad = .7, .roll_rate_rad_s = rate});
        assert(stalled.capture.has(CaptureLimit::Capped));
        assert(stalled.capture.has(CaptureLimit::NoAuthority));
        assert(stalled.capture.has(CaptureLimit::Response));
    }
    const auto singular = assess_roll_budget({1000., 60., 1., .001, 1.4, 40., 1.}, {});
    assert(singular.capture.status == CaptureStatus::Invalid);
    assert(singular.capture.has(CaptureLimit::SingularGeometry));
    const auto extreme = check({49., 170., 170., .02, 1., 5000., 10.}, {.bank_rad = -.7});
    assert(extreme.capture.has(CaptureLimit::TurnLimit));
    assert(extreme.capture.has(CaptureLimit::Capped));
    near(extreme.capture.response_m, capture_distance_cap_m);
}

void invalid()
{
    const auto reject = [](const RollBudgetInput& r) {
        const auto result = assess_roll_budget(straight, r);
        assert(result.capture.status == CaptureStatus::Invalid);
        assert(result.capture.lateral_mps2 == 0. && result.drift_mps == 0.);
    };
    reject({.bank_rad = std::numeric_limits<double>::quiet_NaN()});
    reject({.bank_rad = .701});
    reject({.vertical_mps2 = g - .001});
    reject({.vertical_mps2 = g + 2.001});
    reject({.wind_along_mps = 30.1, .wind_across_mps = 30.});
    reject({.wind_across_mps = std::numeric_limits<double>::infinity()});
    reject({.roll_rate_rad_s = -.01});
    reject({.roll_rate_rad_s = .301});
}
} // namespace

int main()
{
    compare_legacy();
    from_rest();
    both_edges();
    first_crossing();
    observation_axes();
    curved_track();
    wind_and_climb();
    limits();
    invalid();
}
