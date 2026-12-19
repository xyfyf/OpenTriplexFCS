// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed requests only. Reconstruct the actual moment change from each result.
#include "IntegralBudget.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
using Rates = std::array<double, 3>;

IntegralBudget check(const IntegralRequest& x, unsigned limited, unsigned exceeded)
{
    const auto result = limit_integral(x);
    assert(result && result->limited_mask == limited && result->unwind_exceeded_mask == exceeded);
    const auto& y = *result;
    assert(y.growth_fraction >= 0. && y.growth_fraction <= 1.);
    if (exceeded)
        assert(y.growth_fraction == 0.);
    for (unsigned i = 0; i < 3; ++i) {
        const double prior = x.retained_rad_s2[i], goal = x.candidate_rad_s2[i];
        const double value = y.accepted_rad_s2[i];
        const unsigned bit = 1u << i;
        assert(bool(limited & bit) == (value != goal));
        // Derive the end of unwinding from signs and magnitudes alone.
        const bool reverse = (prior < 0.) != (goal < 0.);
        const double base = std::abs(goal) > std::abs(prior) ? prior : goal;
        const double unwound = reverse ? 0. : base;
        assert(value >= std::min(unwound, goal) && value <= std::max(unwound, goal));
        const long double remainder = static_cast<long double>(goal) - unwound;
        const long double expected = unwound + remainder * y.growth_fraction;
        assert(std::abs(expected - value) <= 2.e-16L);

        const double budget_nm = std::max(0., x.box_scale - 1.) * x.floor_nm[i];
        const double spent_nm = std::abs(unwound - prior) * x.inertia_kg_m2[i];
        assert(bool(exceeded & bit) == (spent_nm > budget_nm));
        if (exceeded)
            assert(value == unwound);
        else {
            assert(std::abs(value - prior) * x.inertia_kg_m2[i] <= budget_nm);
            assert(std::abs(value - unwound) * x.inertia_kg_m2[i] <= budget_nm - spent_nm);
        }
    }
    return y;
}

void shared_direction()
{
    // Each axis has 1/64 rad/s^2 to spend. Roll asks for four times that,
    // pitch twice that and yaw uses its exact allowance to unwind.
    IntegralRequest x{
        {.125, -.25, .03125}, {.1875, -.28125, .015625}, {128., 256., 512.}, {4., 8., 16.}, 1.5};
    const auto y = check(x, 3u, 0u);
    assert(y.growth_fraction == .25);
    assert((y.accepted_rad_s2 == Rates{.140625, -.2578125, .015625}));
    for (auto axis : {&x.retained_rad_s2, &x.candidate_rad_s2, &x.inertia_kg_m2, &x.floor_nm})
        std::swap((*axis)[0], (*axis)[2]);
    const auto swapped = check(x, 6u, 0u);
    assert(swapped.growth_fraction == y.growth_fraction);
    assert((swapped.accepted_rad_s2 == Rates{.015625, -.2578125, .140625}));

    // Representative roll, pitch and yaw inertias. Yaw limits all three.
    const IntegralRequest nominal{
        {}, {.0015, -.001, .0005}, {4800., 6200., 8700.}, {100., 100., 50.}, 1.05};
    const auto limited = check(nominal, 7u, 0u);
    const double share = (nominal.box_scale - 1.) * 50. / (8700. * .0005);
    assert(std::abs(limited.growth_fraction - share) < 1.e-14);
    assert(limited.accepted_rad_s2[0] > 0. && limited.accepted_rad_s2[1] < 0.);
    assert(limited.accepted_rad_s2[2] > 0.);
}

void crossing_zero()
{
    for (double sign : {-1., 1.}) {
        // 滚转先花 8 N m 退到零，剩下 4 N m 只够反向增长的四分之一。
        // Pitch could make its entire reversal but retains the common ratio.
        IntegralRequest x{{.125 * sign, -.25 * sign, .25 * sign},
                          {-.25 * sign, .125 * sign, .125 * sign},
                          {64., 32., 16.},
                          {12., 12., 2.},
                          2.};
        const auto y = check(x, 3u, 0u);
        assert(y.growth_fraction == .25);
        assert((y.accepted_rad_s2 == Rates{-.0625 * sign, .03125 * sign, .125 * sign}));

        // Equality spends the entire roll allowance without exceeding it.
        x.floor_nm[0] = 8.;
        const auto exact = check(x, 3u, 0u);
        assert(exact.growth_fraction == 0.);
        assert((exact.accepted_rad_s2 == Rates{0., 0., .125 * sign}));
        x.floor_nm[0] = std::nextafter(8., 0.);
        assert(check(x, 3u, 1u).accepted_rad_s2 == exact.accepted_rad_s2);
        x.floor_nm[2] = 1.;
        assert(check(x, 3u, 5u).accepted_rad_s2 == exact.accepted_rad_s2);

        // No growth remains. A permitted over-budget unwind must still
        // be reported, without claiming the accepted trim was changed.
        x.candidate_rad_s2 = {0., -.125 * sign, .125 * sign};
        assert(check(x, 0u, 5u).accepted_rad_s2 == x.candidate_rad_s2);
        x.floor_nm = {8., 4., 2.};
        assert(check(x, 0u, 0u).growth_fraction == 1.);
    }
}

void no_headroom()
{
    // One pure roll unwind costs 12.5 N m. Even though the other two axes
    // have ample reserve, neither may grow while roll exceeds its budget.
    const IntegralRequest release_only{
        {-.5, .125, 0.}, {-.375, .25, -.125}, {100., 100., 100.}, {12., 99., 99.}, 2.};
    const auto held = check(release_only, 6u, 1u);
    assert((held.accepted_rad_s2 == Rates{-.375, .125, 0.}));

    for (double scale : {0., .9, std::nextafter(1., 0.), 1.}) {
        IntegralRequest x{
            {.125, -.25, 0.}, {.25, -.375, .125}, {1., 1., 1.}, {100., 100., 100.}, scale};
        const auto stopped = check(x, 7u, 0u);
        assert(stopped.growth_fraction == 0. && stopped.accepted_rad_s2 == x.retained_rad_s2);
        x.candidate_rad_s2 = x.retained_rad_s2;
        assert(check(x, 0u, 0u).growth_fraction == 1.);
        x.candidate_rad_s2 = {.0625, .25, -.125};
        const auto release = check(x, 6u, 3u);
        assert((release.accepted_rad_s2 == Rates{.0625, 0., 0.}));
    }
    const IntegralRequest ample{
        {1., -1., 0.}, {-1., 1., 1.}, {1.e6, 1.e6, 1.}, {.01, .01, 1.e5}, 1.e9};
    assert(check(ample, 0u, 0u).growth_fraction == 1.);
}

void rounded_endpoints()
{
    // Extra roll budget is 3/4 of the spacing above .5. The direct
    // interpolation rounds up to a full step and would overspend.
    const double eps = std::numeric_limits<double>::epsilon();
    const IntegralRequest tiny{
        {.5, 0., 0.}, {.625, 1., -.5}, {1., 1., 1.}, {.375, 8., 8.}, 1. + eps};
    assert(std::lerp(.5, .625, 3. * eps) - .5 > .375 * eps);
    const auto y = check(tiny, 7u, 0u);
    assert(y.growth_fraction > 0. && y.growth_fraction <= 2. * eps);
    assert(y.accepted_rad_s2[0] == .5 && y.accepted_rad_s2[1] == y.growth_fraction);
    assert(y.accepted_rad_s2[2] == -.5 * y.growth_fraction);

    // Scaling a one-ULP request by .75 rounds back to its original goal.
    // Only roll actually changes even though the common fraction is < 1.
    const double goal = std::nextafter(.5, 1.);
    const IntegralRequest tiny_change{
        {0., .5, -.5}, {.25, goal, -goal}, {1., 1., 1.}, {.1875, 1., 1.}, 2.};
    const auto rounded = check(tiny_change, 1u, 0u);
    assert(rounded.growth_fraction == .75);
    assert((rounded.accepted_rad_s2 == Rates{.1875, goal, -goal}));
}

void invalid()
{
    const IntegralRequest good{{}, {}, {1., 1., 1.}, {1., 1., 1.}, 1.};
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    for (double value : {nan, inf, -inf, -.01, std::nextafter(1.e9, inf)}) {
        auto bad = good;
        bad.box_scale = value;
        assert(!limit_integral(bad));
    }
    for (unsigned i = 0; i < 3; ++i) {
        for (double value : {nan, inf, -inf, std::nextafter(1., inf), std::nextafter(-1., -inf)}) {
            auto bad = good;
            bad.retained_rad_s2[i] = value;
            assert(!limit_integral(bad));
            bad = good;
            bad.candidate_rad_s2[i] = value;
            assert(!limit_integral(bad));
        }
        for (double value : {nan, inf, -inf, std::nextafter(1., 0.), std::nextafter(1.e6, inf)}) {
            auto bad = good;
            bad.inertia_kg_m2[i] = value;
            assert(!limit_integral(bad));
        }
        for (double value : {nan, inf, -inf, std::nextafter(.01, 0.), std::nextafter(1.e5, inf)}) {
            auto bad = good;
            bad.floor_nm[i] = value;
            assert(!limit_integral(bad));
        }
    }
}
} // namespace

int main()
{
    shared_direction();
    crossing_zero();
    no_headroom();
    rounded_endpoints();
    invalid();
}
