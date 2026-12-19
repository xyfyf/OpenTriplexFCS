// SPDX-License-Identifier: GPL-3.0-or-later
// One control-allocation question. No plant, route or clock is involved.
#include <MomentReserve.hpp>
#include <SupportBalance.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    // Three mirror pairs, two stations vertical and four at 60 degrees.
    constexpr StationValues north{.7, .7, -1.4, .7, .7, -1.4};
    constexpr StationValues east{-4., -1.7, -1.1, 4., 1.7, 1.1};
    constexpr StationValues reaction{.08, -.08, .08, -.08, .08, -.08};
    constexpr StationValues thrust{1000., 1000., 1000., 1000., 1000., 1000.};
    BalanceRequest x{.minimum_up = {1., .5, .5, 1., .5, .5},
                     .required_up_n = 4160.,
                     .horizontal_budget_n = 150.};
    F11Problem p{};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double up = x.minimum_up[j];
        const double along = std::sqrt(1. - up * up);
        x.along[j] = along;
        x.allocated[j] = thrust[j];
        p.lo[j] = thrust[j] - F11_THRUST_STEP_N;
        p.hi[j] = thrust[j] + F11_THRUST_STEP_N;
        p.b[0][j] = 1.;
        p.b[1][j] = -east[j] * up - reaction[j] * along;
        p.b[2][j] = north[j] * up;
        p.b[3][j] = -east[j] * along + reaction[j] * up;
    }
    // q S = 10000 N. Roll surfaces held, two tail surfaces free by .01 rad.
    constexpr double qs = 10000.;
    p.b[1][6] = .8 * qs;
    p.b[1][7] = -.8 * qs;
    p.b[2][8] = p.b[2][9] = .308 * qs;
    p.b[3][8] = .6 * qs;
    p.b[3][9] = -.6 * qs;
    p.lo[8] = p.lo[9] = -.01;
    p.hi[8] = p.hi[9] = .01;

    const auto motors = moment_reserve(p, thrust, x.minimum_up);
    const auto joint = surface_reserve(p, x.allocated, x.minimum_up);
    const auto retained = balance_support(p, x);
    if (!motors || !joint || !retained || retained->status != BalanceStatus::HorizontalLimit)
        return 1;
    std::printf("original %.1f N, motors %.1f N, with tail %.1f N, ignoring moments %.1f N\n",
                motors->baseline_up_n, motors->peak_up_n, joint->peak_up_n, retained->sum_upper_n);

    // The managed law keeps its 150 N horizontal budget. The standalone
    // function can illustrate the cost of a wider budget on the same frame.
    x.horizontal_budget_n = 350.;
    const auto recovery = balance_support(p, x);
    if (!recovery || recovery->status != BalanceStatus::Coordinated)
        return 2;
    std::printf("required %.1f N, restored %.1f N, forward change %.2f N, tail %.5f %.5f rad\n",
                x.required_up_n, recovery->after_up_n, recovery->delta_along_n,
                recovery->command[8], recovery->command[9]);
    for (const auto& row : p.b) {
        double change = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            change += row[j] * (recovery->command[j] - x.allocated[j]);
        if (std::abs(change) > 1.e-7)
            return 3;
    }
    return 0;
}
