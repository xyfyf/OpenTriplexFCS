// SPDX-License-Identifier: GPL-3.0-or-later
// Analytical checks and an independent box/plane intersection oracle.
#include "ForceWindow.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>

namespace
{
using namespace opentriplex;
constexpr StationValues previous{1000., 1000., 1000., 1000., 1000., 1000.};
constexpr StationValues up{1., -.5, .5, -1., 0., .25};
constexpr StationValues along{-.25, .75, .25, -1., .5, 0.};

void near(long double actual, long double expected)
{
    assert(std::abs(actual - expected) < 1.e-8L);
}

double force(const StationValues& axis, const StationValues& thrust)
{
    return std::inner_product(axis.begin(), axis.end(), thrust.begin(), 0.);
}

ForceWindow check(const StationValues& projection, const StationValues& support, double floor,
                  const StationValues& before = previous,
                  const std::optional<ThrustLimits>& limits = {})
{
    const auto result = force_window(projection, support, before, limits, floor);
    assert(result && result->lower_n <= result->upper_n);
    const auto& low = result->low_split_n;
    const auto& high = result->high_split_n;
    assert(force(projection, low) == result->lower_n);
    assert(force(projection, high) == result->upper_n);
    assert(force(support, low) >= floor && force(support, high) >= floor);
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double lower = std::max(0., before[i] - 200.);
        const double upper = std::min(before[i] + 200., limits ? limits->upper_n[i] : 7000.);
        assert(lower <= low[i] && low[i] <= upper);
        assert(lower <= high[i] && high[i] <= upper);
    }
    return *result;
}

void signed_strokes()
{
    // 最大升力 900 N，允许牺牲 250 N。增大航向分力时，先给 1 号站加
    // 400 N，再给 0 号站减 50 N。反向则只给 3 号站加 250 N。
    const auto y = check(along, up, 650.);
    constexpr StationValues low{1200., 800., 1200., 1050., 800., 1200.};
    constexpr StationValues high{1150., 1200., 1200., 800., 1200., 1200.};
    assert(y.low_split_n == low && y.high_split_n == high);
    near(y.lower_n, -50.);
    near(y.upper_n, 712.5);
    auto reverse = along;
    for (auto& value : reverse)
        value = -value;
    const auto reversed = check(reverse, up, 650.);
    assert(reversed.low_split_n == high && reversed.high_split_n == low);
    assert(reversed.lower_n == -y.upper_n && reversed.upper_n == -y.lower_n);

    // At maximum support only the horizontal station still has authority.
    const auto peak = check(along, up, 900.);
    near(peak.lower_n, 200.);
    near(peak.upper_n, 400.);
    assert(!force_window(along, up, previous, {}, std::nextafter(900., 901.)));
    const auto locked = check(along, up, 200., previous, ThrustLimits::uniform(800.));
    assert(locked.lower_n == locked.upper_n && locked.low_split_n == locked.high_split_n);
}

void tied_and_zero()
{
    // Equal efficiency ratios preserve station order, even with unequal
    // direction cosines. A motor with zero objective can keep full lift.
    constexpr StationValues same{1., .5, 0., 0., 0., 0.};
    const auto tied = check(same, same, 1530.);
    assert(tied.lower_n == 1530. && tied.upper_n == 1800.);
    assert(tied.low_split_n[0] == 930. && tied.low_split_n[1] == 1200.);
    const auto flat = check({}, up, 750.);
    assert(flat.lower_n == 0. && flat.upper_n == 0.);
    assert(force(up, flat.low_split_n) == 900. && flat.low_split_n == flat.high_split_n);

    constexpr StationValues push{1., -1., 0., 1., -1., 0.};
    const auto free = check(push, {}, 0.);
    assert(free.lower_n == -800. && free.upper_n == 800.);
    assert(!force_window(push, {}, previous, {}, 1.e-30));
    StationValues down{};
    down.fill(-1.);
    assert(!force_window(push, down, previous, {}, 0.));
    const auto stopped = check(push, down, 0., {});
    assert(stopped.low_split_n == StationValues{} && stopped.high_split_n == StationValues{});
}

void small_coefficients()
{
    // Do not silently discard a small supporting cosine. With subnormal
    // costs, forming the two raw gain/cost ratios would give two infinities.
    constexpr StationValues demand{.75, 1., 0., 0., 0., 0.};
    for (double k : {1.e-12, 1.e-200, std::numeric_limits<double>::denorm_min()}) {
        const StationValues tiny{k, k, 0., 0., 0., 0.};
        const auto y = check(demand, tiny, 2000. * k);
        near(y.low_split_n[0], 1200.);
        near(y.low_split_n[1], 800.);
        near(y.lower_n, 1700.);
        near(y.upper_n, 2100.);
    }
    // One nearly horizontal station next to 1200 N of lift. The floor
    // itself is a rounded double, so solve against its stored value.
    for (double k : {1.e-12, 1.e-13, 1.e-15}) {
        const double high = 1200. + 957. * k;
        const double low = 1200. - 957. * k;
        const auto upward = check({0., 1.}, {1., k}, high);
        const auto downward = check({0., 1.}, {1., -k}, low);
        near(upward.lower_n, (high - 1200.) / k);
        near(downward.upper_n, (1200. - low) / k);
    }
    // A non-binary crossing must stay on the supported side after rounding.
    const auto decimal = check({1.}, {.9}, 800.7);
    near(decimal.lower_n, 800.7 / .9);
    near(decimal.upper_n, 1200.);
}

// Each vertex is either an original corner, or the intersection of the
// support plane with one edge. Inspect all 64 corners and up to 192 edges.
void check_vertices(const StationValues& projection, const StationValues& support, double floor,
                    const StationValues& before, const ThrustLimits& caps)
{
    const auto y = check(projection, support, floor, before, caps);
    long double least = 1.e6L, greatest = -1.e6L;
    const auto include = [&](long double value) {
        least = std::min(least, value);
        greatest = std::max(greatest, value);
    };
    for (unsigned mask = 0; mask < (1u << F11_STATIONS); ++mask) {
        long double lift = 0., objective = 0.;
        StationValues travel{};
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            const double lo = std::max(0., before[i] - 200.);
            const double hi = std::min(caps.upper_n[i], before[i] + 200.);
            const long double thrust = mask & (1u << i) ? hi : lo;
            travel[i] = hi - lo;
            lift += support[i] * thrust;
            objective += projection[i] * thrust;
        }
        if (lift >= floor)
            include(objective);
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            if ((mask & (1u << i)) || support[i] == 0.)
                continue;
            const long double step = (floor - lift) / support[i];
            if (step >= 0. && step <= travel[i])
                include(objective + step * projection[i]);
        }
    }
    near(y.lower_n, least);
    near(y.upper_n, greatest);
}

void unequal_tilts()
{
    // Progressively increasing measured angles. Station 1 cannot rise above
    // its downward slew stop. Station 5 is slew-limited below its cap.
    constexpr StationValues angle_rad{.08, .28, .56, .77, .98, 1.28};
    constexpr StationValues before{1300., 1450., 1800., 2050., 2130., 1980.};
    constexpr ThrustLimits caps{{1400., 1250., 1680., 2070., 2110., 2400.}};
    StationValues forward{}, vertical{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        forward[i] = std::sin(angle_rad[i]);
        vertical[i] = std::cos(angle_rad[i]);
    }
    for (double floor : {0., 6800., 7000., 7200.})
        check_vertices(forward, vertical, floor, before, caps);

    // Both signs can occur in a tilted navigation frame. Check a stopped
    // station, a station near zero, and a 7000 N mechanical limit as well.
    constexpr StationValues mixed{0., 140., 7000., 1700., 2350., 1900.};
    constexpr ThrustLimits limited{{0., 220., 7000., 1500., 2470., 1900.}};
    for (double floor : {0., 2200., 2270., 2300.})
        check_vertices(along, up, floor, mixed, limited);
}

void invalid()
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    for (double bad : {nan, inf, -inf, std::nextafter(-1., -2.), std::nextafter(1., 2.)}) {
        auto broken = along;
        broken.back() = bad;
        assert(!force_window(broken, up, previous, {}, 0.));
        assert(!force_window(along, broken, previous, {}, 0.));
    }
    for (double bad : {nan, inf, -inf, -.001, 100000., 100001.})
        assert(!force_window(along, up, previous, {}, bad));
    for (double bad : {nan, inf, -inf, -.01, 7000.01}) {
        auto before = previous;
        before.front() = bad;
        assert(!force_window(along, up, before, {}, 0.));
        auto limit = ThrustLimits::uniform(7000.);
        limit.upper_n[3] = bad;
        assert(!force_window(along, up, previous, limit, 0.));
    }
    assert(!force_window(along, up, previous, ThrustLimits::uniform(799.), 0.));
    assert(!force_window(along, up, {}, ThrustLimits::uniform(199.), 0.));
}
} // namespace

int main()
{
    signed_strokes();
    tied_and_zero();
    small_coefficients();
    unequal_tilts();
    invalid();
}
