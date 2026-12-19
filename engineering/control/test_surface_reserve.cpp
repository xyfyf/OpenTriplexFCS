// SPDX-License-Identifier: GPL-3.0-or-later
// Closed-form force limits. Rebuild the achieved efforts directly from
// each witness without using the allocator or a second optimizer.
#include "SurfaceReserve.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
using namespace opentriplex;

struct Example {
    F11Problem problem{};
    EffectorValues allocated{};
    StationValues projection{1.};

    void bounds(unsigned i, double low, double initial, double high)
    {
        problem.lo[i] = low;
        allocated[i] = initial;
        problem.hi[i] = high;
    }

    void lock(unsigned i, double value) { bounds(i, value, value, value); }

    void gains(double roll, double pitch, double yaw)
    {
        problem.b[1][6] = roll;
        problem.b[1][7] = -roll;
        problem.b[2][8] = problem.b[2][9] = pitch;
        problem.b[3][8] = yaw;
        problem.b[3][9] = -yaw;
    }

    Example()
    {
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            problem.b[0][i] = 1.;
        bounds(0, 0., 300., 1000.);
        bounds(1, 0., 700., 1000.);
        gains(1000., 1000., 500.);
    }
};

void near(long double value, long double expected)
{
    assert(std::abs(value - expected) < 1.e-6L);
}

long double force(const StationValues& projection, const EffectorValues& values)
{
    long double total = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        total += static_cast<long double>(projection[i]) * values[i];
    return total;
}

SurfaceReserve verify(const Example& x, double expected_n)
{
    const auto& p = x.problem;
    const auto result = surface_reserve(p, x.allocated, x.projection);
    assert(result && result->pivots <= 96u);
    const auto& y = *result;
    for (unsigned i = 0; i < F11_EFFECTORS; ++i) {
        assert(y.peak[i] >= p.lo[i] && y.peak[i] <= p.hi[i]);
        if (p.lo[i] == p.hi[i])
            assert(y.peak[i] == x.allocated[i]);
    }
    for (const auto& row : p.b) {
        long double before = 0., after = 0.;
        for (unsigned i = 0; i < F11_EFFECTORS; ++i) {
            const auto coefficient = static_cast<long double>(row[i]);
            before += coefficient * x.allocated[i];
            after += coefficient * y.peak[i];
        }
        near(after, before);
    }
    near(y.baseline_up_n, force(x.projection, x.allocated));
    near(y.peak_up_n, force(x.projection, y.peak));
    near(y.peak_up_n, expected_n);
    assert(y.peak_up_n >= y.baseline_up_n - 1.e-9);
    assert(y.upper_bound_n >= y.peak_up_n && y.upper_bound_n - y.peak_up_n <= 1.e-6);
    assert(y.upper_bound_n >= expected_n - 1.e-9);
    const auto repeat = surface_reserve(p, x.allocated, x.projection);
    assert(repeat && repeat->peak == y.peak && repeat->pivots == y.pivots);
    assert(repeat->upper_bound_n == y.upper_bound_n);
    return y;
}

void differential_roll()
{
    Example x;
    x.problem.b[1][0] = 1.;
    x.problem.b[1][1] = -1.;
    x.bounds(6, -.15, .05, .20);
    x.bounds(7, -.10, -.02, .08);
    // 舵差由 +.07 变到 -.23，最多抵消 300 N m，能转移 150 N。
    // Moving t newtons from motor 1 to motor 0 adds 2t to roll.
    x.projection = {1., .25};
    const auto positive = verify(x, 450. + .25 * 550.);
    near(positive.peak[0], 450.);
    near(positive.peak[6], -.15);
    near(positive.peak[7], .08);

    // The opposite limit is +.30. Only 115 N can move in reverse.
    x.projection = {-.25, 1.};
    const auto negative = verify(x, -.25 * 185. + 815.);
    near(negative.peak[0], 185.);
    near(negative.peak[6], .20);
    near(negative.peak[7], -.10);
}

void shared_pitch_and_yaw()
{
    for (double sign : {-1., 1.}) {
        Example x;
        x.problem.b[2][0] = 2.;
        x.problem.b[3][0] = sign * .5;
        x.bounds(8, -.15, 0., .2);
        x.bounds(9, -.15, 0., .2);
        // Sum changes by -.002t and difference by -sign*.001t.
        // The two shared surfaces need -.0015t and -.0005t. Pitch
        // and yaw cannot each spend the full travel of the same side.
        const unsigned first = sign > 0. ? 8u : 9u;
        const unsigned other = sign > 0. ? 9u : 8u;
        const auto both = verify(x, 400.);
        near(both.peak[first], -.15);
        near(both.peak[other], -.05);

        x.problem.lo[other] = -.025;
        const auto restricted = verify(x, 350.);
        near(restricted.peak[first], -.075);
        near(restricted.peak[other], -.025);
        x.lock(first, 0.);
        verify(x, 300.);
    }
}

void trimmed_tail()
{
    Example x;
    x.gains(1000., 500., 1000.);
    x.lock(1, 0.);
    x.bounds(5, 0., 700., 1000.);
    x.problem.b[2][5] = -.5;
    x.problem.b[3][5] = 2.;
    x.bounds(8, -.14, -.10, -.03);
    x.bounds(9, -.10, .05, .25);
    // 尾舵初始偏角不为零，正向受第 9 列下限约束，反向受第 8 列下限约束。
    // Transferring t from 5 to 0 needs +.0005t and -.0015t on the
    // two surfaces. Their remaining travel gives -80 <= t <= 100.
    const auto forward = verify(x, 400.);
    near(forward.peak[8], -.05);
    near(forward.peak[9], -.10);
    x.projection = {0., 0., 0., 0., 0., 1.};
    const auto reverse = verify(x, 780.);
    near(reverse.peak[8], -.14);
    near(reverse.peak[9], .17);
}

void combined_axes()
{
    Example x;
    x.bounds(0, 0., 200., 1000.);
    x.bounds(1, 0., 300., 1000.);
    x.bounds(2, 0., 500., 1000.);
    x.bounds(6, -.015, 0., .015);
    x.bounds(7, -.015, 0., .015);
    x.bounds(8, -.20, 0., .20);
    x.bounds(9, -.08, 0., .08);
    x.problem.b[1][0] = 1.;
    x.problem.b[1][1] = -1.;
    x.problem.b[2][0] = x.problem.b[2][1] = 1.;
    x.problem.b[3][0] = .5;
    x.problem.b[3][1] = -.5;
    // Transfers x,y from motor 2 to motors 0,1 need surface changes
    // -x/1000, -y/1000, and a roll difference of (y-x)/1000.
    // Thus y <= 80 and x <= min(200,y+30). Both objectives improve
    // with either transfer. The simultaneous maximum is (110,80).
    x.projection = {1., .5, -.25};
    const auto y = verify(x, 422.5);
    near(y.peak[0], 310.);
    near(y.peak[1], 380.);
    near(y.peak[2], 310.);
    near(y.peak[6], -.015);
    near(y.peak[7], .015);
    near(y.peak[8], -.11);
    near(y.peak[9], -.08);

    // All attainable projections are negative. Zero is not an upper
    // witness, nor can a requested effort replace the achieved rows.
    x.projection = {-.1, -.5, -.9};
    for (auto& value : x.problem.preference)
        value = INFINITY;
    for (auto& value : x.problem.target)
        value = NAN;
    const auto down = verify(x, -500.);
    near(down.baseline_up_n, -620.);

    // Moving an active column to the other end cannot change the bound.
    for (auto& row : x.problem.b)
        std::swap(row[0], row[5]);
    std::swap(x.problem.lo[0], x.problem.lo[5]);
    std::swap(x.problem.hi[0], x.problem.hi[5]);
    std::swap(x.allocated[0], x.allocated[5]);
    std::swap(x.projection[0], x.projection[5]);
    near(verify(x, -500.).peak[5], 310.);
}

void six_tilt_pairs()
{
    // Six-tilt reference geometry, qS = 1000 N, two vertical rotors and
    // four at 60 degrees. Equal transfers within a pair cancel roll and yaw.
    Example x;
    constexpr StationValues north{.7, .7, -1.4, .7, .7, -1.4};
    constexpr StationValues east{-4., -1.7, -1.1, 4., 1.7, 1.1};
    constexpr StationValues torque{.08, -.08, .08, -.08, .08, -.08};
    x.projection = {1., .5, .5, 1., .5, .5};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        x.bounds(j, 800., 1000., 1200.);
        const double up = x.projection[j];
        const double forward = std::sqrt(1. - up * up);
        x.problem.b[1][j] = -east[j] * up - torque[j] * forward;
        x.problem.b[2][j] = north[j] * up;
        x.problem.b[3][j] = -east[j] * forward + torque[j] * up;
    }
    x.gains(800., 308., 600.);
    // 令 A、B、C 为三对电机各自的推力增量，A + B + C = 0。
    // Lift gain is A/2, pitch change is 1.4A + 1.05B. Since B >= -400,
    // with tail travel s the exact limit is A <= min(400,(420+616s)/1.4).
    verify(x, 4150.);
    x.bounds(8, -.1, 0., .1);
    x.bounds(9, -.1, 0., .1);
    const auto limited = verify(x, 4172.);
    near(limited.peak[8], -.1);
    near(limited.peak[9], -.1);
    x.bounds(8, -.25, 0., .25);
    x.bounds(9, -.25, 0., .25);
    verify(x, 4200.);
}

void locked_and_degenerate()
{
    Example x;
    x.gains(300000., 300000., 300000.);
    x.lock(0, 0.);
    x.bounds(1, 1300., 1400., 1570.);
    x.lock(2, 25.);
    x.lock(3, 7000.);
    x.bounds(5, 700., 920., 1000.);
    x.lock(6, .6);
    x.lock(7, -.6);
    x.lock(8, -.6);
    x.lock(9, .6);
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        x.problem.b[1][i] = -10.;
        x.problem.b[2][i] = 1.;
        x.problem.b[3][i] = 10.;
    }
    // The three motor moment rows are multiples of collective. Only
    // stations 1 and 5 can change, with a fixed combined 2320 N.
    x.projection = {1., .75, 0., 0., .5, -.25};
    const auto pair = verify(x, .75 * 1570. - .25 * 750.);
    near(pair.peak[1], 1570.);
    near(pair.peak[5], 750.);
    x.lock(1, 1400.);
    x.lock(5, 920.);
    verify(x, 820.);

    // Repeated columns, repeated bounds, many valid optima. The force,
    // rather than a particular optimum, is the invariant here.
    Example ties;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        ties.bounds(i, 0., 500., 1000.);
    for (unsigned i = F11_STATIONS; i < F11_EFFECTORS; ++i)
        ties.bounds(i, -.6, 0., .6);
    ties.projection.fill(.25);
    verify(ties, 750.);
    ties.projection.fill(0.);
    verify(ties, 0.);
    ties.projection = {1., -1., 1., -1., 1., -1.};
    verify(ties, 3000.);
}

void invalid_inputs()
{
    const auto reject = [](const Example& x) {
        assert(!surface_reserve(x.problem, x.allocated, x.projection));
    };
    const auto bad = [&](auto edit) {
        Example x;
        edit(x.problem);
        reject(x);
    };
    bad([](auto& p) { p.b[0][5] = .99; });
    bad([](auto& p) { p.b[0][9] = .1; });
    bad([](auto& p) { p.b[1][0] = 10.01; });
    bad([](auto& p) { p.b[2][4] = -10.01; });
    bad([](auto& p) { p.b[3][2] = NAN; });
    bad([](auto& p) { p.b[1][6] = p.b[1][7] = 0.; });
    bad([](auto& p) { p.b[2][8] = p.b[2][9] = 0.; });
    bad([](auto& p) { p.b[3][8] = p.b[3][9] = 0.; });
    bad([](auto& p) { p.b[2][8] = p.b[2][9] = -1000.; });
    bad([](auto& p) { p.b[1][7] = -999.; });
    bad([](auto& p) { p.b[2][9] = -1000.; });
    bad([](auto& p) { p.b[3][9] = 500.; });
    bad([](auto& p) { p.b[2][8] = p.b[2][9] = 300001.; });
    bad([](auto& p) { p.b[1][8] = .001; });
    bad([](auto& p) { p.b[2][7] = .001; });
    bad([](auto& p) { p.b[3][6] = -.001; });
    bad([](auto& p) { p.b[1][6] = INFINITY; });
    bad([](auto& p) { p.lo[1] = -.01; });
    bad([](auto& p) { p.hi[1] = 7000.01; });
    bad([](auto& p) { p.lo[6] = -.61; });
    bad([](auto& p) { p.hi[9] = .61; });
    bad([](auto& p) { p.lo[0] = p.hi[0] + 1.; });
    bad([](auto& p) { p.lo[5] = NAN; });
    bad([](auto& p) { p.hi[8] = INFINITY; });
    for (unsigned i = 0; i < F11_EFFECTORS; ++i) {
        Example x;
        x.allocated[i] = x.problem.hi[i] + .01;
        reject(x);
        x.allocated[i] = x.problem.lo[i] - .01;
        reject(x);
        x.allocated[i] = NAN;
        reject(x);
    }
    for (double invalid : {1.01, -1.01, double(NAN)}) {
        Example x;
        x.projection[5] = invalid;
        reject(x);
    }
}
} // namespace

int main()
{
    differential_roll();
    shared_pitch_and_yaw();
    trimmed_tail();
    combined_axes();
    six_tilt_pairs();
    locked_and_degenerate();
    invalid_inputs();
}
