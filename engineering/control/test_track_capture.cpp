// SPDX-License-Identifier: GPL-3.0-or-later
#include "TrackCapture.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

using namespace opentriplex;
namespace
{
constexpr TrackCaptureInput straight{30., 60., 4., 0., 1., 40., .5};

void near(double x, double expected)
{
    assert(std::abs(x - expected) < 1.e-9);
}

TrackCaptureReport check(const TrackCaptureInput& x, CaptureStatus expected)
{
    const auto y = assess_track_capture(x);
    assert(y.status == expected);
    assert(y.restricted() == (expected == CaptureStatus::Restricted));
    assert(std::abs(y.edge_sign) == 1.);
    assert(std::abs(y.lateral_mps2) <= x.lateral_limit_mps2);
    assert(std::isfinite(y.required_mps2) && std::isfinite(y.stopping_m));
    const double distance = x.half_width_m - x.error_m * y.edge_sign;
    near(y.margin_m, distance - y.response_m - y.stopping_m);
    near(y.correction_mps2, -y.edge_sign * y.required_mps2);
    if (distance > 0. && y.available_mps2 > 0.) {
        const double speed = y.max_closing_mps;
        near(speed * x.response_s + .5 * speed * speed / y.available_mps2, distance);
    }
    if (!y.restricted()) {
        assert(y.margin_m >= 0. && y.flags == 0u);
        near(y.lateral_mps2, y.turn_mps2 + y.correction_mps2);
    }
    return y;
}

void straight_boundary()
{
    // 10 m remaining, 2 m response and 8 m braking. Equality is feasible.
    const auto edge = check(straight, CaptureStatus::Correcting);
    near(edge.max_closing_mps, 4.);
    near(edge.outward_mps, 4.);
    near(edge.response_m, 2.);
    near(edge.stopping_m, 8.);
    near(edge.margin_m, 0.);
    near(edge.required_mps2, 1.);
    near(edge.lateral_mps2, -1.);

    auto x = straight;
    x.response_s = .6;
    const auto delayed = check(x, CaptureStatus::Restricted);
    near(delayed.margin_m, -.4);
    assert(delayed.has(CaptureLimit::InsufficientRoom));
    assert(delayed.required_mps2 > 1. && delayed.max_closing_mps < 4.);
    near(delayed.lateral_mps2, -1.);
    x.response_s = 0.;
    const auto immediate = check(x, CaptureStatus::Correcting);
    near(immediate.required_mps2, .8);
    near(immediate.max_closing_mps, std::sqrt(20.));

    x.across_mps = 0.;
    x.error_m = x.half_width_m;
    const auto tangent = check(x, CaptureStatus::Clear);
    near(tangent.margin_m, 0.);
    near(tangent.required_mps2, 0.);
    near(tangent.max_closing_mps, 0.);
}

void inward_and_overshoot()
{
    auto x = straight;
    x.across_mps = -4.;
    const auto inward = check(x, CaptureStatus::Recovering);
    near(inward.edge_sign, -1.);
    near(inward.outward_mps, 0.);
    near(inward.margin_m, 60.);
    near(inward.required_mps2, 8. / 68.);

    // Returning from the right can still cross the left boundary.
    x.across_mps = -13.;
    const auto crossing = check(x, CaptureStatus::Restricted);
    assert(crossing.has(CaptureLimit::InsufficientRoom));
    near(crossing.outward_mps, 0.);
    near(crossing.margin_m, -21.);
    near(crossing.lateral_mps2, 1.);

    x.error_m = 45.;
    x.across_mps = -1.;
    const auto outside = check(x, CaptureStatus::Restricted);
    assert(outside.has(CaptureLimit::Outside) && outside.margin_m > 0.);
    x.error_m = 0.;
    x.across_mps = -1.;
    const auto centred = check(x, CaptureStatus::Correcting);
    near(centred.outward_mps, 1.);
    near(centred.edge_sign, -1.);
}

void turns()
{
    for (double hand : {-1., 1.}) {
        // A 4000 m turn consumes 0.9 of 1.4 m/s². Arresting drift away
        // from the turn centre leaves 0.5, while drift towards it leaves 2.3.
        TrackCaptureInput x{0., 60., -2. * hand, hand / 4000., 1.4, 4., .5};
        const auto outside = check(x, CaptureStatus::Restricted);
        near(outside.turn_mps2, hand * .9);
        near(outside.available_mps2, .5);
        near(outside.stopping_m, 4.);
        near(outside.margin_m, -1.);
        near(outside.lateral_mps2, hand * 1.4);

        x.across_mps = hand * 2.;
        const auto inside = check(x, CaptureStatus::Correcting);
        near(inside.available_mps2, 2.3);
        near(inside.stopping_m, 2. / 2.3);
        near(inside.lateral_mps2, hand * (.9 - 2. / 3.));

        // On the inside of a 1000 m turn the current offset radius
        // is 900 m. The centreline approximation would understate load.
        x = {100. * hand, 30., hand, hand / 1000., 2., 150., .5};
        const auto offset = check(x, CaptureStatus::Correcting);
        near(offset.turn_mps2, hand);
        near(offset.available_mps2, 3.);
        x.error_m *= -1.;
        const auto opposite = check(x, CaptureStatus::Recovering);
        near(opposite.turn_mps2, hand * 900. / 1100.);
    }
}

void loss_of_authority()
{
    auto x = straight;
    x.lateral_limit_mps2 = 0.;
    const auto none = check(x, CaptureStatus::Restricted);
    assert(none.has(CaptureLimit::NoAuthority) && none.has(CaptureLimit::Capped));
    near(none.stopping_m, capture_distance_cap_m);
    near(none.lateral_mps2, 0.);
    x = {0., 50., -1., .001, 2.5, 40., 0.};
    const auto exhausted = check(x, CaptureStatus::Restricted);
    assert(exhausted.has(CaptureLimit::NoAuthority));
    assert(!exhausted.has(CaptureLimit::TurnLimit));
    near(exhausted.available_mps2, 0.);
    x.lateral_limit_mps2 = 1.5;
    x.across_mps = 1.;
    const auto overload = check(x, CaptureStatus::Restricted);
    assert(overload.has(CaptureLimit::TurnLimit) && overload.margin_m > 0.);
    near(overload.lateral_mps2, 1.5);

    x = straight;
    x.response_s = 2.5;
    const auto late = check(x, CaptureStatus::Restricted);
    assert(late.has(CaptureLimit::Response) && late.has(CaptureLimit::Capped));
    near(late.required_mps2, capture_accel_cap_mps2);
    near(late.lateral_mps2, -1.);
    x = straight;
    x.along_mps = -1.;
    assert(check(x, CaptureStatus::Restricted).has(CaptureLimit::NonForward));
}

void invalid()
{
    const auto reject = [](const TrackCaptureInput& x) {
        const auto y = assess_track_capture(x);
        assert(y.status == CaptureStatus::Invalid && y.restricted());
        assert(y.lateral_mps2 == 0. && y.correction_mps2 == 0.);
    };
    auto x = straight;
    x.error_m = 1000.;
    x.curvature_per_m = .001;
    reject(x);
    assert(assess_track_capture(x).has(CaptureLimit::SingularGeometry));
    x.error_m = 1001.;
    reject(x);
    x = straight;
    x.across_mps = std::numeric_limits<double>::quiet_NaN();
    reject(x);
    x = straight;
    x.curvature_per_m = std::numeric_limits<double>::infinity();
    reject(x);
    x = straight;
    x.lateral_limit_mps2 = -1.;
    reject(x);
    x = straight;
    x.half_width_m = 0.;
    reject(x);
    x = straight;
    x.response_s = -1.;
    reject(x);
}
} // namespace

int main()
{
    straight_boundary();
    inward_and_overshoot();
    turns();
    loss_of_authority();
    invalid();
}
