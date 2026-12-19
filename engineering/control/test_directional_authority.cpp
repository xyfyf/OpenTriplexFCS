// SPDX-License-Identifier: GPL-3.0-or-later
// 固定输入与独立顶点核对 / Closed-form examples and a vertex oracle.
#include "DirectionalAuthority.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>

namespace
{
using namespace opentriplex;
constexpr StationValues signed_axis{1., -1., .5, -.5, 0., .25};
constexpr StationValues previous{1000., 1000., 1000., 1000., 1000., 1000.};

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= 1.e-8);
}

double force(const StationValues& projection, const StationValues& thrust)
{
    return std::inner_product(projection.begin(), projection.end(), thrust.begin(), 0.);
}

// A vertex of a box sliced by one plane has at most one free thrust.
// Enumerate those vertices independently of the production fill order.
void compare_vertices(const StationValues& axis, const StationValues& before,
                      const std::optional<ThrustLimits>& limits, double total)
{
    const auto result = directional_authority(axis, before, limits, total);
    assert(result && result->minimum_n <= result->maximum_n);
    StationValues lo{}, hi{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        lo[i] = std::max(0., before[i] - 200.);
        hi[i] = std::min(before[i] + 200., limits ? limits->upper_n[i] : 7000.);
        for (double t : {result->minimum_thrust_n[i], result->maximum_thrust_n[i]})
            assert(lo[i] <= t && t <= hi[i]);
    }
    for (const auto& t : {result->minimum_thrust_n, result->maximum_thrust_n})
        near(std::accumulate(t.begin(), t.end(), 0.), total);
    near(force(axis, result->minimum_thrust_n), result->minimum_n);
    near(force(axis, result->maximum_thrust_n), result->maximum_n);

    double minimum = 1.e6, maximum = -1.e6;
    for (unsigned free = 0; free < F11_STATIONS; ++free) {
        for (unsigned mask = 0; mask < (1u << (F11_STATIONS - 1u)); ++mask) {
            StationValues vertex{};
            unsigned bit = 1u;
            for (unsigned i = 0; i < F11_STATIONS; ++i) {
                if (i == free)
                    continue;
                vertex[i] = (mask & bit) ? hi[i] : lo[i];
                bit <<= 1u;
            }
            vertex[free] = total - std::accumulate(vertex.begin(), vertex.end(), 0.);
            if (vertex[free] < lo[free] || vertex[free] > hi[free])
                continue;
            const double value = force(axis, vertex);
            minimum = std::min(minimum, value);
            maximum = std::max(maximum, value);
        }
    }
    near(result->minimum_n, minimum);
    near(result->maximum_n, maximum);
}

void signed_and_tied()
{
    const auto r = directional_authority(signed_axis, previous, {}, 6000.);
    assert(r && r->minimum_n == -400. && r->maximum_n == 900.);
    constexpr StationValues low{800., 1200., 800., 1200., 1200., 800.};
    constexpr StationValues high{1200., 800., 1200., 800., 800., 1200.};
    assert(r->minimum_thrust_n == low && r->maximum_thrust_n == high);

    for (double cosine : {-1., 0., .75, 1.}) {
        StationValues same{};
        same.fill(cosine);
        const auto tied = directional_authority(same, previous, {}, 5350.);
        constexpr StationValues first{1200., 950., 800., 800., 800., 800.};
        assert(tied && tied->minimum_n == 5350. * cosine && tied->maximum_n == tied->minimum_n);
        assert(tied->minimum_thrust_n == first && tied->maximum_thrust_n == first);
    }
}

void reachable()
{
    constexpr StationValues mixed{0., 199., 200., 1000., 6888., 7000.};
    constexpr ThrustLimits cap{{0., 199., 250., 800., 6999., 7000.}};
    constexpr StationValues repeated{.25, -.875, .25, 1., -.875, .25};
    constexpr StationValues almost{.9, .9, .9000000000000001, .9, .9, .9};
    for (const auto& axis : {signed_axis, repeated, almost}) {
        for (double total : {14288., 14300.5, 14900., 15248.})
            compare_vertices(axis, mixed, cap, total);
        compare_vertices(axis, mixed, {}, 15500.);
        compare_vertices(axis, previous, {}, 5900.125);
    }
    compare_vertices(signed_axis, previous, ThrustLimits::uniform(800.), 4800.);
    compare_vertices(signed_axis, {}, {}, 0.);
    compare_vertices(signed_axis, {}, {}, 1200.);
    StationValues full{};
    full.fill(7000.);
    compare_vertices(signed_axis, full, {}, 42000.);

    // Only the total admits summation noise. The power ceiling and
    // downward slew meet exactly at 800 N on each locked station.
    const auto locked = ThrustLimits::uniform(800.);
    for (double sign : {-1., 1.}) {
        const auto r = directional_authority(signed_axis, previous, locked, 4800. + sign * 5.e-9);
        assert(r && r->minimum_thrust_n == locked.upper_n && r->maximum_thrust_n == locked.upper_n);
        assert(!directional_authority(signed_axis, previous, locked, 4800. + sign * 2.e-8));
    }
}

void invalid()
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double infinity = std::numeric_limits<double>::infinity();
    for (double total : {nan, infinity, -infinity, -1., 4799., 7201.})
        assert(!directional_authority(signed_axis, previous, {}, total));
    for (double value :
         {nan, infinity, -infinity, std::nextafter(1., 2.), std::nextafter(-1., -2.)}) {
        auto axis = signed_axis;
        axis.back() = value;
        assert(!directional_authority(axis, previous, {}, 6000.));
    }
    for (double value : {nan, infinity, -infinity, -.01, 7000.01}) {
        auto bad = previous;
        bad.back() = value;
        assert(!directional_authority(signed_axis, bad, {}, 5000.));
        auto cap = ThrustLimits::uniform(7000.);
        cap.upper_n.back() = value;
        assert(!directional_authority(signed_axis, previous, cap, 6000.));
    }
    auto cap = ThrustLimits::uniform(7000.);
    cap.upper_n[2] = std::nextafter(800., 0.);
    assert(!directional_authority(signed_axis, previous, cap, 6000.));
    assert(!directional_authority(signed_axis, {}, ThrustLimits::uniform(199.), 1100.));
}

void check_interval(const StationValues& axis, const std::optional<ThrustLimits>& caps,
                    double required, double low, double high, double best, double peak)
{
    const auto totals = supported_totals(axis, previous, caps, required);
    assert(totals && totals->possible);
    near(totals->minimum_n, low);
    near(totals->maximum_n, high);
    near(totals->best_total_n, best);
    near(totals->maximum_up_n, peak);
    double peak_end = best;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        if (axis[i] == 0.)
            peak_end += (caps ? std::min(caps->upper_n[i], 1200.) : 1200.) - 800.;
    near(totals->best_maximum_n, peak_end);
    // Cross-check both endpoints and their immediate exterior against
    // the fixed-total optimizer. Every interior total also has a witness
    // by convexity of the station box intersected with the lift floor.
    for (double total : {low, best, peak_end, high, .5 * (low + high)}) {
        const auto r = directional_authority(axis, previous, caps, total);
        assert(r && r->maximum_n + 1.e-8 >= required);
        if (total == best || total == peak_end)
            near(r->maximum_n, peak);
    }
    for (double total : {low - .5, high + .5}) {
        const auto r = directional_authority(axis, previous, caps, total);
        assert(!r || r->maximum_n < required);
    }
}

void support_envelope()
{
    // All-low lift is 200 N. An additional 550 N costs 400 N on +1,
    // then 300 N on +1/2. From all-high, remove 400 N on -1 and
    // another 100 N on -1/2. The zero-cosine station widens the peak.
    check_interval(signed_axis, {}, 750., 5500., 6700., 6000., 900.);
    check_interval(signed_axis, {}, 900., 6000., 6400., 6000., 900.);
    check_interval(signed_axis, {}, 0., 4800., 7200., 6000., 900.);
    const auto missed = supported_totals(signed_axis, previous, {}, std::nextafter(900., 901.));
    assert(missed && !missed->possible && missed->maximum_up_n == 900.);
    assert(missed->best_total_n == 6000. && missed->minimum_n == 0. && missed->maximum_n == 0.);
    assert(missed->best_maximum_n == 6400.);
    constexpr ThrustLimits caps{{900., 900., 1000., 1050., 800., 800.}};
    check_interval(signed_axis, caps, 350., 5000., 5200., 5100., 400.);
    check_interval(signed_axis, caps, 400., 5100., 5100., 5100., 400.);
    check_interval(signed_axis, ThrustLimits::uniform(800.), 200., 4800., 4800., 4800., 200.);

    StationValues axis{};
    check_interval(axis, {}, 0., 4800., 7200., 4800., 0.);
    axis.fill(.1);
    check_interval(axis, {}, 600., 6000., 7200., 7200., 720.);
    axis.fill(1.e-12);
    check_interval(axis, {}, 6.e-9, 6000., 7200., 7200., 7.2e-9);
    axis.fill(-.125);
    const auto downward = supported_totals(axis, previous, {}, 0.);
    assert(downward && !downward->possible && downward->maximum_up_n == -600.);
    assert(downward->best_total_n == 4800.);
    const auto stopped = supported_totals(axis, {}, {}, 0.);
    assert(stopped && stopped->possible && stopped->minimum_n == 0. && stopped->maximum_n == 0.);
    assert(stopped->maximum_up_n == 0. && stopped->best_total_n == 0.);
}

void flat_peak()
{
    // No upward projection: every admissible total is equally good,
    // even if the requested support is positive and unattainable.
    const auto horizontal = supported_totals({}, previous, {}, 20.);
    assert(horizontal && !horizontal->possible && horizontal->maximum_up_n == 0.);
    assert(horizontal->best_total_n == 4800. && horizontal->best_maximum_n == 7200.);

    // Three downward stations must stop at 800 N. The zero-cosine
    // stations retain their separate electrical and slew constraints.
    constexpr StationValues axes{-.5, 0., -.5, -0., -.5, 0.};
    constexpr ThrustLimits caps{{1200., 950., 1200., 1100., 1200., 7000.}};
    const auto mixed = supported_totals(axes, previous, caps, 0.);
    assert(mixed && !mixed->possible && mixed->maximum_up_n == -1200.);
    assert(mixed->best_total_n == 4800. && mixed->best_maximum_n == 5650.);
    for (double amount : {4800., 5000., 5650., 5651.}) {
        const auto y = directional_authority(axes, previous, caps, amount);
        assert(y);
        near(y->maximum_n, amount <= 5650. ? -1200. : -1200.5);
    }
}

void invalid_floor()
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    for (double required : {nan, -1., 100001., std::numeric_limits<double>::infinity()})
        assert(!supported_totals(signed_axis, previous, {}, required));
    const auto unreachable = supported_totals(signed_axis, previous, {}, 100000.);
    assert(unreachable && !unreachable->possible);
    auto bad = signed_axis;
    bad.back() = nan;
    assert(!supported_totals(bad, previous, {}, 0.));
    assert(!supported_totals(signed_axis, bad, {}, 0.));
    assert(!supported_totals(signed_axis, previous, ThrustLimits::uniform(799.), 0.));
}
} // namespace

int main()
{
    signed_and_tied();
    reachable();
    invalid();
    support_envelope();
    flat_peak();
    invalid_floor();
}
