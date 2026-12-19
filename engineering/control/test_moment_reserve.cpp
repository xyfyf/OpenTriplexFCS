// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed analytical allocations, including the six-station aircraft geometry.
#include "MomentReserve.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>

namespace
{
using namespace opentriplex;
constexpr StationValues initial{1000., 1000., 1000., 1000., 1000., 1000.};
constexpr StationValues alternating{1., -1., 1., -1., 1., -1.};
constexpr StationValues north{.7, .7, -1.4, .7, .7, -1.4};
constexpr StationValues east{-4., -1.7, -1.1, 4., 1.7, 1.1};
constexpr StationValues torque{.08, -.08, .08, -.08, .08, -.08};
double total_error{}, moment_error{}, peak_error{};

F11Problem box()
{
    F11Problem p{};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        p.b[0][j] = 1.;
        p.lo[j] = 800.;
        p.hi[j] = 1200.;
    }
    return p;
}

MomentReserve check(const F11Problem& p, const StationValues& projection, unsigned rank,
                    double peak, const StationValues& start = initial)
{
    const auto result = moment_reserve(p, start, projection);
    assert(result && result->rank == rank);
    assert(result->evaluations > 0u && result->evaluations <= 240u);
    const auto& x = result->peak_n;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        assert(p.lo[j] <= x[j] && x[j] <= p.hi[j]);
    // Check all original rows directly, including rows that do not
    // increase the rank and contributions from immovable stations.
    for (unsigned i = 0; i < 4; ++i) {
        const double a = std::inner_product(start.begin(), start.end(), p.b[i], 0.);
        const double b = std::inner_product(x.begin(), x.end(), p.b[i], 0.);
        auto& error = i ? moment_error : total_error;
        error = std::max(error, std::abs(a - b));
        assert(std::abs(a - b) <= 1.e-8);
    }
    const double base = std::inner_product(start.begin(), start.end(), projection.begin(), 0.);
    const double value = std::inner_product(x.begin(), x.end(), projection.begin(), 0.);
    assert(base == result->baseline_up_n && value == result->peak_up_n && value >= base);
    peak_error = std::max(peak_error, std::abs(value - peak));
    assert(std::abs(value - peak) <= 1.e-8);
    const auto repeat = moment_reserve(p, start, projection);
    assert(repeat && repeat->peak_n == x && repeat->evaluations == result->evaluations);
    return *result;
}

void dependent_rows()
{
    auto p = box();
    const StationValues axis{1., -1., .5, -.5, 0., .25};
    const auto simple = check(p, axis, 1u, 900.);
    assert(simple.evaluations == 192u);
    assert(check(p, {}, 1u, 0.).peak_n == initial);
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double arm = static_cast<double>(j) - 2.;
        p.b[1][j] = arm;
        p.b[2][j] = 2. * arm + 1.;
        p.b[3][j] = 3. - arm;
    }
    // Symmetric end stations can both reach either stop. All column
    // pairs are independent, exercising the 15 * 16 enumeration bound.
    const auto full = check(p, {1., 0., 0., 0., 0., 1.}, 2u, 2400.);
    assert(full.evaluations == 240u);
    check(p, {-1., 0., 0., 0., 0., -1.}, 2u, -1600.);

    // Three separate two-station sums, with a redundant yaw row.
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        p.b[1][j] = j < 2u ? 1. : 0.;
        p.b[2][j] = j == 2u || j == 3u ? 1. : 0.;
        p.b[3][j] = p.b[1][j] - p.b[2][j];
    }
    check(p, alternating, 3u, 1200.);
    p.lo[0] = p.hi[0] = 1000.;
    const auto locked = check(p, alternating, 3u, 800.);
    assert(locked.peak_n[0] == 1000. && locked.peak_n[1] == 1000.);
}

void no_freedom()
{
    auto p = box();
    p.b[1][0] = p.b[2][1] = p.b[3][2] = 1.;
    check(p, alternating, 4u, 400.);
    p.lo[3] = p.hi[3] = p.lo[4] = p.hi[4] = 1000.;
    const auto unique = check(p, alternating, 4u, 0.);
    assert(unique.peak_n == initial && unique.evaluations == 1u);
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (j != 1u)
            p.lo[j] = p.hi[j] = 1000.;
    assert(check(p, alternating, 1u, 0.).peak_n == initial);
    p.lo[1] = p.hi[1] = 1000.;
    assert(check(p, alternating, 0u, 0.).peak_n == initial);
}

void small_rows()
{
    auto p = box();
    constexpr StationValues first{1., 0., 0., 0., 0., 0.};
    // Even a very small pitch arm can pin the entire first station.
    p.b[2][0] = 1.e-20;
    assert(check(p, first, 2u, 1000.).peak_n == initial);
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        p.b[2][i] = 1.;
    p.b[2][0] = std::nextafter(1., 2.);
    assert(check(p, first, 2u, 1000.).peak_n == initial);

    // Two almost proportional rows. Losing the small independent term
    // would permit a fictitious extra 200 N on the second station.
    p = box();
    p.b[1][0] = p.b[2][0] = 1.;
    p.b[2][1] = 1.e-14;
    assert(!moment_reserve(p, initial, {0., 1., 0., 0., 0., 0.}));
    // Subtraction relative to station zero would erase this term
    // altogether. Rechecking the rank at other origins catches it.
    p.b[2][1] = 1.e-20;
    assert(!moment_reserve(p, initial, {0., 1., 0., 0., 0., 0.}));
    const auto tiny = check(box(), {1.e-16, 0., 0., 0., 0., 0.}, 1u, 1.2e-13);
    assert(tiny.peak_n[0] == 1200.);
}

void common_tilt()
{
    // No upward gain exists at common tilt, even with CG offsets.
    // At exact horizontal the common pitch arm is a multiple of total.
    for (double angle : {0., .31, .91, 1.4, F11_HALF_PI - 1.e-9, F11_HALF_PI}) {
        auto p = box();
        const double c = angle == F11_HALF_PI ? 0. : std::cos(angle);
        const double s = std::sin(angle);
        StationValues up{};
        up.fill(c);
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            const double arm = east[j] - .03;
            p.b[1][j] = -arm * c - torque[j] * s;
            p.b[2][j] = (north[j] - .05) * c - .1 * s;
            p.b[3][j] = -arm * s + torque[j] * c;
        }
        const auto y = check(p, up, c == 0. ? 3u : 4u, 6000. * c);
        assert(y.peak_n == initial);
    }
}

void paired_airframe()
{
    // Mirror pairs cancel roll and yaw. For pair-sum increments A,B,C,
    // the remaining equalities are A+B+C=0 and .7A+.35B-1.4C=0.
    // Lift change = -.5B, maximized when both B motors reach 800 N.
    constexpr StationValues up{1., .5, 1., 1., .5, 1.};
    auto p = box();
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double forward = std::sqrt(1. - up[j] * up[j]);
        p.b[1][j] = -east[j] * up[j] - torque[j] * forward;
        p.b[2][j] = north[j] * up[j];
        p.b[3][j] = -east[j] * forward + torque[j] * up[j];
    }
    const auto y = check(p, up, 4u, 5200.);
    assert(std::abs(y.peak_n[1] - 800.) < 1.e-8 && std::abs(y.peak_n[4] - 800.) < 1.e-8);
    StationValues reverse{};
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        reverse[i] = -up[i];
    check(p, reverse, 4u, -4800.);
    // The frozen surfaces and the requested target do not enter any
    // of the achieved motor equalities.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    p.b[2][7] = p.target[3] = p.lo[9] = p.hi[6] = p.preference[2] = nan;
    assert(check(p, up, 4u, 5200.).peak_n == y.peak_n);
}

void asymmetric()
{
    const StationValues start{940.5, 1010.5, 1002., 950., 1166., 1100.};
    // The first three thrusts are fixed by moments. Transfer 25.5 N
    // from the negative projection to the positive one, up to its cap.
    auto p = box();
    p.b[1][0] = 1.;
    p.b[2][1] = 2.;
    p.b[3][2] = -3.;
    p.hi[4] = 1191.5;
    p.lo[3] = 944.;
    const double base = std::inner_product(start.begin(), start.end(), alternating.begin(), 0.);
    const auto y = check(p, alternating, 4u, base + 51., start);
    assert(y.peak_n[4] == p.hi[4]);
}

void independent_upper_bound()
{
    // Unequal tilt at every station. All terms in the projection except
    // the two explicit increments belong to the row space, so the box
    // alone proves that no feasible gain can exceed .25*1 + .3*2 N.
    constexpr StationValues angles{.31, .81, .97, 1.12, 1.31, 1.42};
    constexpr StationValues start{1041.7, 953.2, 957.9, 1047.8, 977.1, 992.3};
    auto p = box();
    StationValues axis{};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double c = std::cos(angles[j]), s = std::sin(angles[j]);
        p.b[1][j] = -east[j] * c - torque[j] * s;
        p.b[2][j] = north[j] * c - .1 * s;
        p.b[3][j] = -east[j] * s + torque[j] * c;
        axis[j] = .2 + .02 * p.b[1][j] - .1 * p.b[2][j] + .015 * p.b[3][j];
    }
    p.hi[0] = start[0] + 1.;
    p.lo[5] = start[5] - 2.;
    axis[0] += .25;
    axis[5] -= .3;
    const double base = std::inner_product(start.begin(), start.end(), axis.begin(), 0.);
    const auto y = check(p, axis, 4u, base + .85, start);
    assert(y.peak_n[0] == p.hi[0] && y.peak_n[5] == p.lo[5]);
}

void invalid()
{
    const auto valid = box();
    for (double bad :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
          -std::numeric_limits<double>::infinity()}) {
        auto p = valid;
        p.b[3][5] = bad;
        assert(!moment_reserve(p, initial, alternating));
        p = valid;
        p.lo[0] = bad;
        assert(!moment_reserve(p, initial, alternating));
        p = valid;
        p.hi[0] = bad;
        assert(!moment_reserve(p, initial, alternating));
        auto allocation = initial;
        allocation[1] = bad;
        assert(!moment_reserve(valid, allocation, alternating));
        auto axis = alternating;
        axis[5] = bad;
        assert(!moment_reserve(valid, initial, axis));
    }
    auto p = valid;
    p.b[0][2] = std::nextafter(1., 0.);
    assert(!moment_reserve(p, initial, alternating));
    p = valid;
    p.hi[1] = std::nextafter(1000., 0.);
    assert(!moment_reserve(p, initial, alternating));
    p = valid;
    p.lo[0] = 1001.;
    assert(!moment_reserve(p, initial, alternating));
    p = valid;
    p.hi[2] = 7001.;
    assert(!moment_reserve(p, initial, alternating));
    auto axis = alternating;
    axis[2] = -1.001;
    assert(!moment_reserve(valid, initial, axis));
}
} // namespace

int main()
{
    dependent_rows();
    no_freedom();
    small_rows();
    common_tilt();
    paired_airframe();
    asymmetric();
    independent_upper_bound();
    invalid();
    std::printf("Maximum reconstruction errors %.3g N total, %.3g N m moment, %.3g N peak\n",
                total_error, moment_error, peak_error);
}
