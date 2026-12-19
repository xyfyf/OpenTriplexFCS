// SPDX-License-Identifier: GPL-3.0-or-later
// One allocation for a three-axis request. Fixed analytical examples.
#include "MomentRay.hpp"
#include "AxisReserve.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
using namespace opentriplex;
long double worst_total{}, worst_moment{}, worst_gap{}, worst_reference{};
unsigned most_pivots{};

struct Case {
    F11Problem p{};
    EffectorValues start{};
    StationValues up{};
    double floor{};

    Case()
    {
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            p.b[0][j] = up[j] = 1.;
            p.lo[j] = p.hi[j] = start[j] = 1000.;
        }
    }
    std::optional<MomentRay> solve(const MomentVector& request) const
    {
        return moment_ray(p, start, up, floor, request);
    }
};

double magnitude(const MomentVector& v)
{
    return std::max({std::abs(v[0]), std::abs(v[1]), std::abs(v[2])});
}

MomentRay verify(const Case& t, const MomentVector& v)
{
    const auto y = t.solve(v);
    assert(y && y->scale >= 0. && y->upper_scale >= y->scale && y->pivots <= 96u);
    const auto again = t.solve(v);
    assert(again && again->command == y->command && again->scale == y->scale &&
           again->upper_scale == y->upper_scale && again->pivots == y->pivots);
    most_pivots = std::max(most_pivots, y->pivots);
    const long double gap = (y->upper_scale - y->scale) * magnitude(v);
    assert(gap <= 1.e-6L);
    worst_gap = std::max(worst_gap, gap);
    long double support = 0.;
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        assert(t.p.lo[j] <= y->command[j] && y->command[j] <= t.p.hi[j]);
        if (j < F11_STATIONS)
            support += static_cast<long double>(t.up[j]) * y->command[j];
    }
    assert(support + 1.e-8L >= t.floor);
    for (unsigned row = 0; row < 4u; ++row) {
        long double delta = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            delta += (static_cast<long double>(y->command[j]) - t.start[j]) * t.p.b[row][j];
        const long double wanted = row ? static_cast<long double>(v[row - 1u]) * y->scale : 0.;
        const long double error = std::abs(delta - wanted);
        auto& worst = row ? worst_moment : worst_total;
        worst = std::max(worst, error);
        assert(error <= (row ? 1.e-7L : 1.e-8L));
    }
    return *y;
}

MomentRay expect(const Case& t, const MomentVector& v, double expected)
{
    const auto y = verify(t, v);
    const long double error = std::abs(y.scale - expected) * magnitude(v);
    worst_reference = std::max(worst_reference, error);
    assert(error <= 1.e-7L);
    assert((y.upper_scale - expected) * magnitude(v) >= -1.e-8);
    if (expected == 0.)
        assert(y.scale == 0. && y.command == t.start);
    return y;
}

Case shared_tail()
{
    Case t;
    for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j) {
        t.p.lo[j] = -.1;
        t.p.hi[j] = .1;
    }
    t.p.b[1][6] = 1000.;
    t.p.b[1][7] = -1000.;
    t.p.b[2][8] = t.p.b[2][9] = 1000.;
    t.p.b[3][8] = 500.;
    t.p.b[3][9] = -500.;
    t.floor = 6000.;
    return t;
}

void shared_travel()
{
    auto t = shared_tail();
    // Each request separately fits: 200 roll, 200 pitch, 100 yaw.
    // Together, d8+d9=.2t and d8-d9=.2t require d8=.2t, so t <= .5.
    const auto y = expect(t, {200., 200., 100.}, .5);
    assert(std::abs(y.command[8] - .1) < 1.e-12 && std::abs(y.command[9]) < 1.e-12);
    expect(t, {-200., -200., -100.}, .5);
    expect(t, {.01, .01, .005}, 10000.);
    expect(t, {-100000., -100000., -50000.}, .001);
    t.p.lo[8] = -.03;
    t.p.lo[9] = -.08;
    t.p.hi[9] = .07;
    expect(t, {-200., 200., -100.}, .35);
    expect(t, {200., -200., 100.}, .4);
    // A held trim offset belongs to the achieved moment, not to t*v.
    t.start[8] = .04;
    expect(t, {200., 200., 100.}, .3);
    t.p.lo[8] = t.p.hi[8] = t.start[8];
    expect(t, {200., 200., 100.}, 0.);
    expect(t, {-200., 200., -100.}, .35);
}

void coupled_motors()
{
    Case t;
    for (unsigned j = 0; j < 2u; ++j) {
        t.p.lo[j] = 800.;
        t.p.hi[j] = 1200.;
    }
    t.p.b[1][0] = -2.;
    t.p.b[2][0] = 1.;
    t.p.b[3][0] = -.5;
    t.up = {1., .25};
    t.floor = 1175.;
    // No pure-axis change is available. The coupled increment
    // (-2,1,-.5)*d0 is feasible for d0 in [-100,200].
    const auto separate = axis_reserve(t.p, t.start, t.up, t.floor);
    assert(separate);
    for (unsigned i = 0; i < 3u; ++i)
        assert(separate->negative[i].available_nm == 0. &&
               separate->positive[i].available_nm == 0.);
    expect(t, {2., -1., .5}, 100.);
    expect(t, {-2., 1., -.5}, 200.);
    expect(t, {2., -1., 0.}, 0.);
    expect(t, {2., -1., .501}, 0.);
    t.floor = 1250.;
    expect(t, {2., -1., .5}, 0.);
    t.floor += 2.e-8;
    assert(!t.solve({2., -1., .5}));
}

Case aircraft()
{
    Case t;
    // Six vertical stations, qS=1000 N and +/-0.014 rad surface motion.
    constexpr StationValues north{.7, .7, -1.4, .7, .7, -1.4};
    constexpr StationValues east{-4., -1.7, -1.1, 4., 1.7, 1.1};
    constexpr StationValues torque{.08, -.08, .08, -.08, .08, -.08};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        t.p.lo[j] = 800.;
        t.p.hi[j] = 1200.;
        t.p.b[1][j] = -east[j];
        t.p.b[2][j] = north[j];
        t.p.b[3][j] = torque[j];
    }
    for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j) {
        t.p.lo[j] = -.014;
        t.p.hi[j] = .014;
    }
    t.p.b[1][6] = 800.;
    t.p.b[1][7] = -800.;
    t.p.b[2][8] = t.p.b[2][9] = 308.;
    t.p.b[3][8] = 600.;
    t.p.b[3][9] = -600.;
    t.floor = 6000.;
    return t;
}

void single_axes()
{
    const auto t = aircraft();
    const auto separate = axis_reserve(t.p, t.start, t.up, t.floor);
    assert(separate);
    for (unsigned axis = 0; axis < 3u; ++axis) {
        for (double request : {-.01, .01, -100000., 100000.}) {
            MomentVector v{};
            v[axis] = request;
            const auto& end = request < 0. ? separate->negative[axis] : separate->positive[axis];
            const auto y = expect(t, v, end.available_nm / std::abs(request));
            assert(y.command == end.command && y.pivots == end.pivots);
            assert(y.upper_scale == end.upper_nm / std::abs(request));
        }
    }
}

void shared_aircraft()
{
    const auto t = aircraft();
    // Maximize roll + 2*pitch + yaw independently. The three highest
    // scoring stations are 0,1,4. Give each +200 N, the rest -200 N.
    // The four surface signs are +,-,+,+. This gives the following
    // exact boundary point. Any larger multiple exceeds that upper bound.
    const auto y = expect(t, {1622.4, 848.624, 32.}, 1.);
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double expected = j == 0 || j == 1 || j == 4 ? 1200. : 800.;
        assert(std::abs(y.command[j] - expected) < 1.e-7);
    }
    expect(t, {-1622.4, -848.624, -32.}, 1.);
    // For the three independent maxima a different supporting plane
    // is tight. With weights (12,16,255), subtracting 11.2 times the
    // collective leaves motor gains (68.4,0,0,-68.4,0,-67.2).
    // Roll uses both ailerons, and yaw uses opposite tail deflections.
    constexpr double bound = 204. * 200. + 12. * 22.4 + 255. * 16.8;
    constexpr double demand = 12. * 2533.4 + 16. * 848.624 + 255. * 86.048;
    expect(t, {2533.4, 848.624, 86.048}, bound / demand);
}

void support_plane()
{
    auto t = aircraft();
    for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j)
        t.p.lo[j] = t.p.hi[j] = 0.;
    // A prescribed conservative up projection. At fixed collective,
    // every additional N m of motor roll now costs exactly 0.1 N of
    // upward support. Only the positive direction spends that margin.
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        t.up[j] = .5 - .1 * t.p.b[1][j];
    t.floor = 2960.;
    expect(t, {1600., 840., 32.}, .25);
    expect(t, {-1600., -840., -32.}, 1.);
}

void widely_spaced()
{
    auto t = shared_tail();
    t.p.b[1][6] = 100000.;
    t.p.b[1][7] = 0.;
    t.p.b[2][8] = .001;
    t.p.b[2][9] = t.p.b[3][8] = 0.;
    t.p.b[3][9] = 1.e-10;
    const auto y = expect(t, {100000., .001, -1.e-10}, .1);
    assert(std::abs(y.command[8] - .1) < 1.e-9 && std::abs(y.command[9] + .1) < 1.e-9);
    t.p.b[3][9] = 0.;
    expect(t, {100000., .001, -1.e-10}, 0.);
    expect(t, {100000., .001, 0.}, .1);
    t.p.b[1][6] = .25;
    expect(t, {1., 0., std::numeric_limits<double>::denorm_min()}, 0.);
}

void trimmed_corners()
{
    auto t = aircraft();
    constexpr StationValues angles{.31, .81, .97, 1.12, 1.31, 1.42};
    t.floor = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double lateral = t.p.b[1][j], reaction = t.p.b[3][j];
        const double c = std::cos(angles[j]), s = std::sin(angles[j]);
        t.p.b[1][j] = lateral * c - reaction * s;
        t.p.b[2][j] *= c;
        t.p.b[3][j] = lateral * s + reaction * c;
        t.up[j] = c;
        t.floor += c * t.start[j];
    }
    // Unequal measured tilt, a locked motor, one locked surface and
    // one electrical cap. The achieved support is exactly the floor.
    t.p.hi[0] = 1040.;
    t.p.lo[3] = t.p.hi[3] = t.start[3];
    t.p.lo[7] = t.p.hi[7] = t.start[7] = .17;
    for (unsigned i = 0; i < 8u; ++i) {
        const MomentVector v{i & 1u ? 140. : -140., i & 2u ? 50. : -50., i & 4u ? 20. : -20.};
        const auto y = verify(t, v);
        assert(y.command[3] == t.start[3] && y.command[7] == t.start[7]);
        const MomentVector twice{2. * v[0], 2. * v[1], 2. * v[2]};
        expect(t, twice, .5 * y.scale);
    }
}

void invalid()
{
    auto t = shared_tail();
    assert(!t.solve({}));
    assert(!t.solve({.009, -.009, std::nextafter(.01, 0.)}));
    assert(!t.solve({1., -std::nextafter(100000., 100001.), 1.}));
    for (unsigned i = 0; i < 3u; ++i) {
        MomentVector v{1., 2., 3.};
        v[i] = std::numeric_limits<double>::quiet_NaN();
        assert(!t.solve(v));
        v[i] = -std::numeric_limits<double>::infinity();
        assert(!t.solve(v));
    }
    t.p.b[0][1] = 0.;
    assert(!t.solve({1., 2., 3.}));
    t = Case{};
    expect(t, {1., 2., 3.}, 0.);
}
} // namespace

int main()
{
    shared_travel();
    coupled_motors();
    single_axes();
    shared_aircraft();
    support_plane();
    widely_spaced();
    trimmed_corners();
    invalid();
    std::printf("Maximum errors %.3Lg N total, %.3Lg N m ray, %.3Lg N m analytical, "
                "%.3Lg N m dual gap, %u pivots\n",
                worst_total, worst_moment, worst_reference, worst_gap, most_pivots);
}
