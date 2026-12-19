// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed analytic checkpoints only. No vehicle or controller state.
#include "VerticalPath.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

using namespace opentriplex;

namespace
{
constexpr OtLeg line{.path = {.kind = OT_LINE},
                     .length = 1400.,
                     .initial_h = 20.,
                     .final_h = 40.,
                     .climb_start = 100.,
                     .climb_end = 1300.};

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= 1.e-10);
}

VerticalPathReport evaluate(const OtLeg& leg, double along, double v, double a)
{
    VerticalPathReport r{};
    assert(vertical_path(leg, along, v, a, r));
    assert(valid_vertical_path_report(r) && r.has(VerticalLimit::Active));
    assert(r.has(VerticalLimit::NoSpeedInterval) == (r.min_speed_mps > r.max_speed_mps));
    assert(r.has(VerticalLimit::NoAccelerationInterval) == (r.min_accel_mps2 > r.max_accel_mps2));
    if (r.within_limits()) {
        assert(r.min_speed_mps <= v && v <= r.max_speed_mps);
        assert(r.min_accel_mps2 <= a && a <= r.max_accel_mps2);
        assert(std::abs(r.climb_mps) <= 2. && std::abs(r.climb_accel_mps2) <= .5);
    }
    return r;
}

void level_and_tangencies()
{
    assert(valid_vertical_path_report({}) && !VerticalPathReport{}.within_limits());
    for (double s : {-1., 0., 100., 1300., 1400., 1500.}) {
        const auto y = evaluate(line, s, 80., -3.);
        assert(y.within_limits());
        assert(y.has(VerticalLimit::InitialLevel) == (s <= 100.));
        assert(y.has(VerticalLimit::FinalLevel) == (s >= 1300.));
        assert(y.height_m == (s <= 100. ? 20. : 40.));
        assert(y.slope == 0. && y.curvature_per_m == 0.);
        assert(y.climb_mps == 0. && y.climb_accel_mps2 == 0.);
        assert(y.min_speed_mps == 0. && y.max_speed_mps == 80.);
        assert(y.min_accel_mps2 == -3. && y.max_accel_mps2 == 3.);
    }
    OtLeg arc = line;
    arc.path = {.kind = OT_ORBIT, .radius = -3200.};
    arc.climb_start = 0.;
    arc.climb_end = arc.length;
    const auto mid = evaluate(arc, 700., 56., -1.);
    near(mid.height_m, 30.);
    near(mid.climb_mps, 1.5);
    near(mid.climb_accel_mps2, -1.875 / 70.);
    assert(evaluate(arc, arc.length, 80., 3.).has(VerticalLimit::FinalLevel));
    arc.final_h = arc.initial_h;
    const auto flat = evaluate(arc, 350., 80., 3.);
    assert(flat.within_limits() && flat.climb_mps == 0. && flat.climb_accel_mps2 == 0.);
    assert(vertical_speed_ceiling(arc, 3.) == 80.);
}

void geometry_and_retiming()
{
    const auto mid = evaluate(line, 700., 60., 1.2);
    near(mid.height_m, 30.);
    near(mid.slope, .03125);
    near(mid.curvature_per_m, 0.);
    near(mid.climb_mps, 1.875);
    near(mid.climb_accel_mps2, .0375);
    near(mid.max_speed_mps, 64.);
    const auto slower = evaluate(line, 700., 40., -.8);
    assert(slower.height_m == mid.height_m && slower.slope == mid.slope);
    near(slower.climb_mps, 1.25);
    near(slower.climb_accel_mps2, -.025);
    const auto edge = evaluate(line, 700., std::nextafter(64., 65.), 1.2);
    assert(edge.within_limits() && edge.climb_mps == 2.);
    const auto rapid = evaluate(line, 700., 65., .1);
    assert(!rapid.within_limits() && rapid.has(VerticalLimit::ClimbRate));
    assert(rapid.has(VerticalLimit::NoAccelerationInterval));
    near(rapid.climb_mps, 2.03125);
    near(rapid.max_speed_mps, 64.);

    // At u=1/4 the blend is 53/512, the derivatives are 135/128
    // and 45/8 before scaling by height and distance.
    auto q = evaluate(line, 400., 80., 0.);
    near(q.height_m, 20. + 20. * 53. / 512.);
    near(q.slope, .017578125);
    near(q.curvature_per_m, .000078125);
    near(q.climb_accel_mps2, .5);
    assert(q.within_limits());
    near(q.min_accel_mps2, -3.);
    near(q.max_accel_mps2, 0.);
    q = evaluate(line, 400., 80., 1.2);
    assert(!q.within_limits() && q.has(VerticalLimit::Acceleration));
    near(q.climb_accel_mps2, .52109375);
    near(q.max_speed_mps, std::sqrt(.47890625 / .000078125));
    assert(evaluate(line, 400., q.max_speed_mps, 1.2).within_limits());
    const auto tail = evaluate(line, 1000., 80., 1.2);
    assert(tail.within_limits());
    near(tail.min_accel_mps2, 0.);
    near(tail.max_accel_mps2, 3.);
    near(tail.climb_accel_mps2, -.47890625);

    OtLeg descending = line;
    descending.initial_h = 40.;
    descending.final_h = 20.;
    const auto down = evaluate(descending, 400., 80., 1.2);
    near(down.climb_mps, -q.climb_mps);
    near(down.climb_accel_mps2, -q.climb_accel_mps2);
    near(down.max_speed_mps, q.max_speed_mps);
    near(down.max_accel_mps2, q.max_accel_mps2);
}

void interval_edges()
{
    // Deliberately steep geometry to exercise both nonzero roots.
    const OtLeg steep{.path = {.kind = OT_LINE},
                      .length = 50.,
                      .initial_h = 20.,
                      .final_h = 30.,
                      .climb_end = 50.};
    const auto q = evaluate(steep, 12.5, 3., -3.);
    assert(q.within_limits());
    near(q.min_speed_mps, std::sqrt(.1328125 / .0225));
    near(q.max_speed_mps, std::sqrt(1.1328125 / .0225));
    near(q.min_accel_mps2, -3.);
    near(q.max_accel_mps2, .2975 / .2109375);
    assert(evaluate(steep, 12.5, q.min_speed_mps, -3.).within_limits());
    assert(evaluate(steep, 12.5, 3., q.max_accel_mps2).within_limits());
    assert(!evaluate(steep, 12.5, q.min_speed_mps - .01, -3.).within_limits());
    const auto blocked = evaluate(steep, 25., 6., 2.);
    assert(blocked.has(VerticalLimit::NoSpeedInterval));
    assert(blocked.has(VerticalLimit::NoAccelerationInterval));
    const auto change_accel = evaluate(steep, 25., 3., 2.);
    assert(change_accel.has(VerticalLimit::NoSpeedInterval));
    near(change_accel.min_accel_mps2, -4. / 3.);
    near(change_accel.max_accel_mps2, 4. / 3.);
    assert(vertical_speed_ceiling(steep, 3.) == 0.);
    near(vertical_speed_ceiling(line, 0.), 64.);
    const double guarded = vertical_speed_ceiling(steep, .8);
    near(guarded, std::sqrt(.2 * 50. * 50. / (5.774 * 10.)));
    const double peak = 25. - 25. / std::sqrt(3.);
    assert(evaluate(steep, peak, guarded, .8).within_limits());
    assert(evaluate(steep, 50. - peak, guarded, -.8).within_limits());
}

void integrity()
{
    const auto original = evaluate(line, 400., 60., 1.);
    auto copy = original;
    copy.flags |= 128u;
    assert(!valid_vertical_path_report(copy));
    copy = original;
    copy.climb_accel_mps2 -= copy.slope;
    assert(!valid_vertical_path_report(copy));
    copy = original;
    copy.max_speed_mps += .1;
    assert(!valid_vertical_path_report(copy));
    copy = original;
    copy.flags = 0;
    assert(!valid_vertical_path_report(copy));
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    copy = original;
    copy.speed_mps = nan;
    assert(!valid_vertical_path_report(copy));
    copy = original;
    assert(!vertical_path(line, nan, 50., 0., copy));
    assert(!vertical_path(line, 300., -1., 0., copy));
    assert(!vertical_path(line, 300., 50., 3.01, copy));
    OtLeg invalid = line;
    invalid.climb_start = invalid.climb_end;
    assert(!vertical_path(invalid, 300., 50., 0., copy));
    assert(vertical_speed_ceiling(invalid, 0.) == -1.);
    invalid = line;
    invalid.climb_end = line.length + .1;
    assert(!vertical_path(invalid, 300., 50., 0., copy));
    invalid = line;
    invalid.path.kind = OT_TANGENT;
    assert(!vertical_path(invalid, 300., 50., 0., copy));
    assert(vertical_speed_ceiling(line, nan) == -1.);
    assert(copy == original);
}
} // namespace

int main()
{
    level_and_tangencies();
    geometry_and_retiming();
    interval_edges();
    integrity();
}
