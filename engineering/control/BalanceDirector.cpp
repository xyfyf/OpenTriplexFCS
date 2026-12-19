// SPDX-License-Identifier: GPL-3.0-or-later
// 从本帧初始分配出发。只有整套替代指令能补齐缺口才更新执行器。
#include "BalanceDirector.hpp"
#include "PropulsionAxes.hpp"
#include "SupportBalance.hpp"
#include "ThrustBounds.hpp"
#include "TiltReach.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
StationValues copy_stations(const double (&data)[F11_STATIONS]) noexcept
{
    StationValues result{};
    std::copy_n(data, F11_STATIONS, result.begin());
    return result;
}

Attitude attitude(const F11Sense& m) noexcept
{
    return {m.nav.q[0], m.nav.q[1], m.nav.q[2], m.nav.q[3]};
}

std::optional<TiltReach> reach(const F11Sense& m, const F11Actuators& original, double last,
                               double proposed, double required) noexcept
{
    return solve_tilt_reach(attitude(m), copy_stations(m.feedback.tilt),
                            copy_stations(original.thrust), last, proposed, required);
}

std::optional<BalanceRequest> request(const F11Sense& m, const F11Actuators& original,
                                      double course, double angle, double required) noexcept
{
    const auto q = attitude(m);
    const auto current = propulsion_axes(q, copy_stations(m.feedback.tilt), course);
    StationValues common{};
    common.fill(angle);
    const auto end = propulsion_axes(q, common, course);
    if (!current || !end)
        return std::nullopt;
    BalanceRequest x{.along = current->along,
                     .right = current->right,
                     .required_up_n = required,
                     .horizontal_budget_n = horizontal_transfer_budget_n};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        x.allocated[i] = original.thrust[i];
        x.minimum_up[i] = std::min(current->up[i], end->up[i]);
    }
    std::copy_n(original.surface, F11_SURFACES, x.allocated.begin() + F11_STATIONS);
    return x;
}

bool unchanged_classification(unsigned axis, double residual, double before) noexcept
{
    const double alarm = axis == 3u ? 50. : 150.;
    return std::abs(residual - before) <= 1.e-6 &&
           (std::abs(residual) > alarm) == (std::abs(before) > alarm);
}

bool empty(const OtBalanceReport& r) noexcept
{
    for (double n : r.original_thrust_n)
        if (n != 0.)
            return false;
    for (double rad : r.original_surface_rad)
        if (rad != 0.)
            return false;
    return r.check_tilt_rad == 0. && r.before_up_n == 0. && r.after_up_n == 0. &&
           r.delta_along_n == 0. && r.delta_right_n == 0.;
}

bool original_allowed(const F11Actuators& original, const F11Actuators& previous,
                      const F11ThrustLimits& limits) noexcept
{
    if (!f11_bounds(&original) || !valid_thrust_bounds(previous, limits))
        return false;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (original.thrust[i] < std::max(0., previous.thrust[i] - F11_THRUST_STEP_N) ||
            original.thrust[i] > thrust_upper_bound(previous, limits, i))
            return false;
    }
    for (unsigned j = 0; j < F11_SURFACES; ++j)
        if (std::abs(original.surface[j] - previous.surface[j]) > F11_SURFACE_STEP_RAD + 1.e-12)
            return false;
    return true;
}
} // namespace

bool rebalance_allocation(const F11Problem& p, const F11Sense& m, const F11Flight& flight,
                          F11Action& action) noexcept
{
    const double floor = flight.request.min_projected_support;
    if (floor == 0. || action.wing.mode == OT_FALLBACK)
        return true;
    action.balance.method = OT_BALANCE_UNCHANGED;
    const double required = std::max(0., floor - m.wing_fraction) * m.mass * F11_G;
    const double previous = flight.previous.tilt[0];
    const auto& original = action.command;
    const auto first = reach(m, original, previous, action.tilt_ref, required);
    if (!first)
        return false;
    // Do not spend motor or surface travel merely to tilt faster. A
    // feasible reduced angle is already sufficient at this publication.
    if (first->feasible)
        return true;

    const auto x =
        request(m, original, action.wing.track.course, first->allowed_tilt_rad, required);
    if (!x)
        return false;
    const auto solution = balance_support(p, *x);
    if (!solution)
        return false;
    if (!solution->changed())
        return true;

    auto staged = original;
    const auto& new_command = solution->command;
    std::copy_n(new_command.begin(), F11_STATIONS, staged.thrust);
    std::copy_n(new_command.begin() + F11_STATIONS, F11_SURFACES, staged.surface);
    const auto final = reach(m, staged, previous, action.tilt_ref, required);
    if (!final || !final->feasible || !equivalent_efforts(m, original, staged))
        return true; // retain the original split and its physical warning

    double residual[4]{};
    for (unsigned i = 0; i < 4; ++i) {
        residual[i] = p.target[i];
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            residual[i] -= p.b[i][j] * new_command[j];
        if (!unchanged_classification(i, residual[i], action.residual[i]))
            return true;
    }
    auto& report = action.balance;
    const bool same_surfaces =
        std::equal(original.surface, original.surface + F11_SURFACES, staged.surface);
    report.method = same_surfaces ? OT_BALANCE_MOTORS : OT_BALANCE_COORDINATED;
    std::copy_n(original.thrust, F11_STATIONS, report.original_thrust_n);
    std::copy_n(original.surface, F11_SURFACES, report.original_surface_rad);
    report.check_tilt_rad = first->allowed_tilt_rad;
    report.before_up_n = solution->before_up_n;
    report.after_up_n = solution->after_up_n;
    report.delta_along_n = solution->delta_along_n;
    report.delta_right_n = solution->delta_right_n;
    std::copy_n(residual, 4u, action.residual);
    action.command = staged;
    return true;
}

bool review_balance(const F11Sense& m, const F11Actuators& previous, const F11ThrustLimits& limits,
                    const F11Actuators& command, const OtVectorReport& vector,
                    const OtBalanceReport& report) noexcept
{
    if (!(vector.flags & OT_VECTOR_ACTIVE))
        return report.method == OT_BALANCE_NONE && empty(report);
    if (report.method == OT_BALANCE_UNCHANGED)
        return empty(report);
    if ((vector.flags & OT_VECTOR_SHORT) ||
        !(report.before_up_n < vector.required_up_n && report.after_up_n >= vector.required_up_n))
        return false;
    auto original = command;
    std::copy_n(report.original_thrust_n, F11_STATIONS, original.thrust);
    std::copy_n(report.original_surface_rad, F11_SURFACES, original.surface);
    const bool same =
        std::equal(original.surface, original.surface + F11_SURFACES, command.surface);
    if (report.method != (same ? OT_BALANCE_MOTORS : OT_BALANCE_COORDINATED) ||
        !original_allowed(original, previous, limits) || !equivalent_efforts(m, original, command))
        return false;

    const auto first =
        reach(m, original, previous.tilt[0], vector.proposed_tilt_rad, vector.required_up_n);
    if (!first || first->feasible || first->allowed_tilt_rad != report.check_tilt_rad ||
        std::abs(first->allowed_up_n - report.before_up_n) > 1.e-8)
        return false;
    const auto x =
        request(m, original, vector.course_rad, report.check_tilt_rad, vector.required_up_n);
    if (!x)
        return false;
    double along = 0., right = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double delta = command.thrust[i] - original.thrust[i];
        along += x->along[i] * delta;
        right += x->right[i] * delta;
    }
    const auto lift = [&](const F11Actuators& data) {
        return std::inner_product(x->minimum_up.begin(), x->minimum_up.end(), data.thrust, 0.);
    };
    return lift(original) == report.before_up_n && lift(command) == report.after_up_n &&
           along == report.delta_along_n && right == report.delta_right_n &&
           std::hypot(along, right) <= horizontal_transfer_budget_n;
}
} // namespace opentriplex
