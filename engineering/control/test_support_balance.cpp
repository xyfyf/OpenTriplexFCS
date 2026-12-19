// SPDX-License-Identifier: GPL-3.0-or-later
// Keep achieved forces and moments while recovering a missing component.
#include "SupportBalance.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;

struct Case {
    F11Problem problem{};
    BalanceRequest request{.required_up_n = 4100., .horizontal_budget_n = 350.};

    Case()
    {
        // Three mirror pairs. First pair vertical, other motors have a
        // 60 degree forward tilt. These are fixed axes, not a manoeuvre.
        constexpr StationValues x{.7, .7, -1.4, .7, .7, -1.4};
        constexpr StationValues y{-4., -1.7, -1.1, 4., 1.7, 1.1};
        constexpr StationValues reaction{.08, -.08, .08, -.08, .08, -.08};
        request.minimum_up = {1., .5, .5, 1., .5, .5};
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            const double up = request.minimum_up[j];
            const double forward = std::sqrt(1. - up * up);
            request.along[j] = forward;
            request.allocated[j] = 1000.;
            problem.lo[j] = 800.;
            problem.hi[j] = 1200.;
            problem.b[0][j] = 1.;
            problem.b[1][j] = -y[j] * up - reaction[j] * forward;
            problem.b[2][j] = x[j] * up;
            problem.b[3][j] = -y[j] * forward + reaction[j] * up;
        }
        problem.b[1][6] = 800.;
        problem.b[1][7] = -800.;
        problem.b[2][8] = problem.b[2][9] = 308.;
        problem.b[3][8] = 600.;
        problem.b[3][9] = -600.;
        for (unsigned j = 6; j < F11_EFFECTORS; ++j) {
            problem.lo[j] = -.1;
            problem.hi[j] = .1;
        }
        // A requested moment can be very different from the currently
        // achieved value, and is not a license to change the latter.
        problem.target[2] = 3000.;
    }

    SupportBalance run(BalanceStatus status) const
    {
        const auto result = balance_support(problem, request);
        assert(result && result->status == status);
        const auto& y = *result;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            assert(y.command[j] >= problem.lo[j] && y.command[j] <= problem.hi[j]);
        for (const auto& row : problem.b) {
            double residual = 0.;
            for (unsigned j = 0; j < F11_EFFECTORS; ++j)
                residual += row[j] * (y.command[j] - request.allocated[j]);
            assert(std::abs(residual) < 1.e-7);
        }
        if (y.changed()) {
            assert(y.after_up_n >= request.required_up_n);
            assert(y.after_up_n <= request.required_up_n + 1.1e-7);
            assert(std::hypot(y.delta_along_n, y.delta_right_n) <= request.horizontal_budget_n);
        } else {
            assert(y.command == request.allocated);
            assert(y.after_up_n == y.before_up_n && y.delta_along_n == 0. && y.delta_right_n == 0.);
        }
        return y;
    }
};

void motor_then_tail()
{
    Case c;
    c.request.required_up_n = 4000.;
    const auto unchanged = c.run(BalanceStatus::Supported);
    assert(unchanged.before_up_n == 4000. && unchanged.sum_upper_n == 4200.);
    assert(!unchanged.motor_vertices && !unchanged.surface_pivots);
    c.request.required_up_n = 4080.;
    const auto motors = c.run(BalanceStatus::Motors);
    assert(motors.motor_vertices && !motors.surface_pivots);
    for (unsigned j = 6; j < F11_EFFECTORS; ++j)
        assert(motors.command[j] == 0.);
    assert(std::abs(motors.delta_along_n + 80. * std::sqrt(3.)) < 1.e-6);
    c.request.required_up_n = 4160.;
    const auto joint = c.run(BalanceStatus::Coordinated);
    assert(joint.motor_vertices && joint.surface_pivots);
    assert(joint.command[8] < 0. && joint.command[9] < 0.);
    assert(joint.command[8] > -.1 && joint.command[9] > -.1);
    // The same total can give 4200 N with no torque requirement. At this
    // pitch travel it can only provide 4172 N while retaining all moments.
    c.request.required_up_n = 4173.;
    c.run(BalanceStatus::MomentLimited);
    c.request.required_up_n = 4201.;
    const auto impossible = c.run(BalanceStatus::SumLimited);
    assert(!impossible.motor_vertices && !impossible.surface_pivots);
}

void keep_original()
{
    Case c;
    c.request.horizontal_budget_n = 150.;
    c.run(BalanceStatus::HorizontalLimit);
    c.request.horizontal_budget_n = 300.;
    c.request.required_up_n = 4160.;
    for (unsigned j = 6; j < F11_EFFECTORS; ++j)
        c.problem.lo[j] = c.problem.hi[j] = 0.;
    c.run(BalanceStatus::MomentLimited);
    c.problem.lo[9] = -.1;
    c.problem.b[3][9] = -599.; // unsupported surface mixing
    c.run(BalanceStatus::Unverified);

    const auto reject = [](auto damage) {
        Case input;
        damage(input);
        assert(!balance_support(input.problem, input.request));
    };
    reject([](auto& x) { x.request.minimum_up[0] = 1.01; });
    reject([](auto& x) { x.request.allocated[1] = 799.; });
    reject([](auto& x) { x.request.allocated[6] = .11; });
    reject([](auto& x) { x.request.horizontal_budget_n = -.01; });
    reject([](auto& x) { x.problem.b[0][3] = .99; });
    reject([](auto& x) { x.problem.hi[5] = std::numeric_limits<double>::infinity(); });
    reject([](auto& x) { x.request.along[2] = std::numeric_limits<double>::quiet_NaN(); });
}
} // namespace

int main()
{
    motor_then_tail();
    keep_original();
}
