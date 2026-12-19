// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed one-frame margins. Expected gains use independent closed forms.
#include "AxisReserve.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
using namespace opentriplex;
using Triple = std::array<double, 3>;

struct Case {
    F11Problem p{};
    EffectorValues x{};
    StationValues up{};
    double floor{};

    Case()
    {
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            p.b[0][i] = 1.;
            up[i] = 1.;
            set(i, 1000., 1000., 1000.);
        }
    }

    void set(unsigned j, double low, double initial, double high)
    {
        p.lo[j] = low;
        x[j] = initial;
        p.hi[j] = high;
    }
};

long double worst_force{}, worst_moment{}, worst_floor{}, worst_gap{}, worst_peak{};
unsigned most_pivots{};

void endpoint(const Case& test, unsigned axis, int sign, const AxisEndpoint& point)
{
    assert(point.pivots <= 96u && point.available_nm >= 0. && point.upper_nm >= point.available_nm);
    most_pivots = std::max(most_pivots, point.pivots);
    const auto& y = point.command;
    long double lift = 0.;
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        assert(test.p.lo[j] <= y[j] && y[j] <= test.p.hi[j]);
        if (j < F11_STATIONS)
            lift += static_cast<long double>(test.up[j]) * y[j];
    }
    worst_floor = std::max(worst_floor, test.floor - lift);
    assert(lift + 1.0001e-8L >= test.floor);
    for (unsigned i = 0; i < 4; ++i) {
        long double delta = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            delta += (static_cast<long double>(y[j]) - test.x[j]) * test.p.b[i][j];
        if (i == axis + 1u)
            delta -= sign * point.available_nm;
        auto& error = i ? worst_moment : worst_force;
        error = std::max(error, std::abs(delta));
        assert(std::abs(delta) <= (i ? 1.e-7L : 1.e-8L));
    }
    const long double gap = point.upper_nm - point.available_nm;
    worst_gap = std::max(worst_gap, gap);
    assert(gap <= 1.e-6L);
}

AxisReserve verify(const Case& test)
{
    const auto result = axis_reserve(test.p, test.x, test.up, test.floor);
    const auto again = axis_reserve(test.p, test.x, test.up, test.floor);
    assert(result && again);
    for (unsigned axis = 0; axis < 3u; ++axis) {
        for (int sign : {-1, 1}) {
            const auto& a = sign > 0 ? result->positive[axis] : result->negative[axis];
            const auto& b = sign > 0 ? again->positive[axis] : again->negative[axis];
            endpoint(test, axis, sign, a);
            assert(a.command == b.command && a.available_nm == b.available_nm &&
                   a.upper_nm == b.upper_nm && a.pivots == b.pivots);
        }
    }
    return *result;
}

void expect(const Case& test, Triple negative, Triple positive)
{
    const auto y = verify(test);
    for (unsigned i = 0; i < 3u; ++i) {
        const auto check = [](const AxisEndpoint& point, double target) {
            const long double error =
                std::abs(static_cast<long double>(point.available_nm) - target);
            worst_peak = std::max(worst_peak, error);
            assert(error <= 1.e-7L && point.upper_nm >= target - 1.e-8);
        };
        check(y.negative[i], negative[i]);
        check(y.positive[i], positive[i]);
    }
}

void motor_exchange()
{
    Case t;
    t.set(0, 800., 1000., 1200.);
    t.set(1, 950., 1000., 1090.);
    t.p.b[1][0] = 1.;
    t.p.b[1][1] = -1.;
    // d0 = -d1 in [-90,50]. The lift floor further imposes d0 >= -20.
    t.up = {1., 0.};
    t.floor = 980.;
    expect(t, {40.}, {100.});
    t.up = {-.5, 1.};
    t.floor = 485.;
    expect(t, {180.}, {20.}); // now d0 <= 10
    t.up = {1., 0.};
    t.floor = 1000. + 5.e-9;
    expect(t, {}, {100.}); // accept only the initial rounding discrepancy
    t.floor = 1000. + 2.e-8;
    assert(!axis_reserve(t.p, t.x, t.up, t.floor));
    t.floor = 980.;
    t.p.b[1][6] = 1000.;
    t.p.b[1][7] = -1000.;
    t.set(6, -.02, .01, .04);
    t.set(7, -.01, 0., .04);
    // Independent differential travel adds -70 and +40 N m.
    expect(t, {110.}, {140.});
    for (auto& row : t.p.b)
        std::swap(row[0], row[5]);
    std::swap(t.p.lo[0], t.p.lo[5]);
    std::swap(t.p.hi[0], t.p.hi[5]);
    std::swap(t.x[0], t.x[5]);
    std::swap(t.up[0], t.up[5]);
    expect(t, {110.}, {140.});
}

void tail_sharing()
{
    Case t;
    t.p.b[2][8] = t.p.b[2][9] = 1000.;
    t.p.b[3][8] = 500.;
    t.p.b[3][9] = -500.;
    t.set(8, -.05, .04, .08);
    t.set(9, -.07, -.01, .07);
    // Pitch requires equal changes in [-.06,.04], yaw requires
    // opposite changes with the first side in [-.08,.04].
    expect(t, {0., 120., 80.}, {0., 80., 40.});
    t.set(8, .04, .04, .04);
    expect(t, {}, {}); // a single moving tail cannot preserve its peer axis
    t.set(9, -.01, -.01, -.01);
    expect(t, {}, {});
}

void dependent_rows()
{
    Case t;
    t.set(0, 800., 1000., 1200.);
    t.set(1, 800., 1000., 1200.);
    t.p.b[1][0] = t.p.b[2][0] = 1.;
    expect(t, {}, {});
    t.p.b[2][0] = 1.e-16; // still prevents independent roll
    expect(t, {}, {});
    t.p.b[2][0] = 1.;
    t.p.b[1][8] = 1000.;
    t.p.b[2][8] = -1000.;
    t.set(8, -.1, 0., .1);
    expect(t, {200., 200.}, {200., 200.});
    for (auto& v : t.p.preference)
        v = std::numeric_limits<double>::quiet_NaN();
    for (auto& v : t.p.target)
        v = std::numeric_limits<double>::infinity();
    expect(t, {200., 200.}, {200., 200.});
}

void one_sided_equality()
{
    // The third motor is at its lower stop. Holding pitch requires
    // d2 = -epsilon*d1. No positive roll is possible, however small
    // the pitch coefficient of station 1 happens to be.
    Case t;
    t.set(0, 800., 1000., 1200.);
    t.set(1, 800., 1000., 1200.);
    t.set(2, 0., 0., 100.);
    t.p.b[1][1] = 1.;
    t.p.b[2][1] = 1.e-16;
    t.p.b[2][2] = 1.;
    expect(t, {200., 0., 0.}, {0., 100., 0.});
}

Case airframe(const StationValues& tilt, double pressure_area, double travel = .014)
{
    Case t;
    constexpr StationValues north{.7, .7, -1.4, .7, .7, -1.4};
    constexpr StationValues east{-4., -1.7, -1.1, 4., 1.7, 1.1};
    constexpr StationValues torque{.08, -.08, .08, -.08, .08, -.08};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        t.set(j, 800., 1000., 1200.);
        const double c = tilt[j] == F11_HALF_PI ? 0. : std::cos(tilt[j]);
        const double s = std::sin(tilt[j]);
        t.up[j] = c;
        t.p.b[1][j] = -east[j] * c - torque[j] * s;
        t.p.b[2][j] = north[j] * c;
        t.p.b[3][j] = -east[j] * s + torque[j] * c;
    }
    for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j)
        t.set(j, -travel, 0., travel);
    t.p.b[1][6] = .8 * pressure_area;
    t.p.b[1][7] = -.8 * pressure_area;
    t.p.b[2][8] = t.p.b[2][9] = .308 * pressure_area;
    t.p.b[3][8] = .6 * pressure_area;
    t.p.b[3][9] = -.6 * pressure_area;
    return t;
}

void paired_geometry()
{
    // Let A,B,C be left-minus-right motor changes for the mirrored
    // pairs. At vertical tilt roll = 4A + 1.7B + 1.1C and yaw =
    // .08(A-B+C). Each difference can range from -400 to 400 N.
    auto t = airframe({}, 0.);
    t.floor = 6000.;
    constexpr Triple bare{2280., 840., 68.8};
    expect(t, bare, bare);
    t = airframe({}, 1000.);
    // With surfaces, maximum roll uses (400,400,210) plus 22.4 N m.
    // Maximum yaw uses (65.6,-400,400) plus 16.8 N m. Transferring
    // 400 N off the aft pair adds 840 N m to 8.624 N m of tail pitch.
    constexpr Triple assisted{2533.4, 848.624, 86.048};
    expect(t, assisted, assisted);
    for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j)
        t.set(j, 0., 0., 0.);
    expect(t, bare, bare);
    StationValues horizontal{};
    horizontal.fill(F11_HALF_PI);
    constexpr Triple exchanged{68.8, 0., 2280.};
    expect(airframe(horizontal, 0.), exchanged, exchanged);
}

void uneven_axes()
{
    for (double pressure : {0., 1000., 30000.}) {
        auto t = airframe({.31, .81, .97, 1.12, 1.31, 1.42}, pressure);
        t.set(0, 0., 0., 0.);
        t.set(3, 870., 970., 1030.);
        t.set(7, -.01, -.01, -.01);
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            t.floor += t.up[j] * t.x[j];
        const auto y = verify(t);
        for (unsigned i = 0; i < 3u; ++i) {
            assert(y.negative[i].command[0] == 0.);
            assert(y.positive[i].command[7] == -.01);
        }
    }
}

void at_the_stops()
{
    // A constrained allocation can sit on several faces at once. The
    // equality rows must still distinguish stopped and movable surfaces.
    for (double pressure : {0., 1.e-6, 1., 45000.}) {
        auto t = airframe({.72, .72, .72, .72, .72, .72}, pressure);
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            t.x[j] = j % 2u ? t.p.hi[j] : t.p.lo[j];
        verify(t);
        t.set(1, 7000., 7000., 7000.);
        t.set(6, .6, .6, .6);
        t.set(9, -.6, -.6, -.6);
        verify(t);
    }
    auto t = airframe({}, 0., .6);
    t.p.b[1][6] = t.p.b[2][8] = t.p.b[2][9] = t.p.b[3][8] = 300000.;
    t.p.b[1][7] = t.p.b[3][9] = -300000.;
    verify(t);
}

void invalid()
{
    const auto reject = [](const Case& t) { assert(!axis_reserve(t.p, t.x, t.up, t.floor)); };
    auto t = airframe({}, 1000.);
    t.floor = -.1;
    reject(t);
    t = airframe({}, 1000.);
    t.p.b[0][0] = .999;
    reject(t);
    t = airframe({}, 1000.);
    t.p.b[0][7] = .01;
    reject(t);
    t = airframe({}, 1000.);
    t.p.hi[0] = 7001.;
    reject(t);
    t = airframe({}, 1000.);
    t.p.lo[9] = -.61;
    reject(t);
    t = airframe({}, 1000.);
    t.up[1] = -1.01;
    reject(t);
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        t = airframe({}, 1000.);
        t.x[j] = t.p.hi[j] + .01;
        reject(t);
        t.x[j] = std::numeric_limits<double>::quiet_NaN();
        reject(t);
        t = airframe({}, 1000.);
        t.p.b[2][j] = std::numeric_limits<double>::infinity();
        reject(t);
    }
}
} // namespace

int main()
{
    motor_exchange();
    tail_sharing();
    dependent_rows();
    one_sided_equality();
    paired_geometry();
    uneven_axes();
    at_the_stops();
    invalid();
    std::printf("Maximum errors %.3Lg N total, %.3Lg N lift shortfall, %.3Lg N m moment, "
                "%.3Lg N m analytical, %.3Lg N m dual gap, %u pivots\n",
                worst_force, worst_floor, worst_moment, worst_peak, worst_gap, most_pivots);
}
