// SPDX-License-Identifier: GPL-3.0-or-later
// 总推力固定。每次只改变一个力矩，其余两个力矩保持已经实现的值。
#include "AxisReserve.hpp"
#include "BoundedPolytope.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr unsigned variables = F11_EFFECTORS - 1u;
constexpr unsigned anchor_band = variables;
constexpr unsigned lift_band = anchor_band + 1u;
constexpr unsigned hold_band = lift_band + 1u;
using Solver = balance::BoundedPolytope<variables, hold_band + 2u>;
constexpr double force_tolerance = 1.e-8;
constexpr double moment_tolerance = 1.e-7;
constexpr double gap_tolerance = 1.e-6;

struct Input {
    const F11Problem& p;
    const EffectorValues& start;
    const StationValues& up;
    double minimum;
};

double lift(const StationValues& up, const EffectorValues& command) noexcept
{
    return std::inner_product(up.begin(), up.end(), command.begin(), 0.);
}

bool valid(Input x) noexcept
{
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        const bool motor = j < F11_STATIONS;
        if (!(x.p.lo[j] >= (motor ? 0. : -.6) && x.p.hi[j] <= (motor ? 7000. : .6) &&
              x.p.lo[j] <= x.start[j] && x.start[j] <= x.p.hi[j] &&
              x.p.b[0][j] == (motor ? 1. : 0.)))
            return false;
        if (motor && !(std::abs(x.up[j]) <= 1.))
            return false;
        for (unsigned row = 1; row <= 3; ++row)
            if (!(std::abs(x.p.b[row][j]) <= (motor ? 10. : 3.e5)))
                return false;
    }
    return x.minimum >= 0. && x.minimum <= lift(x.up, x.start) + force_tolerance;
}

struct Travel {
    // Keep motor and surface coordinates dimensionless. One full stroke
    // is the supplied movement window, including power caps and locks.
    unsigned anchor{};
    std::array<unsigned, variables> index{};
    Solver::Direction stroke{};
    std::array<Solver::Direction, 3> moment{};
    Solver::Region region{};
};

Travel reduce(Input x) noexcept
{
    Travel t{};
    const auto width = [&](unsigned j) { return x.p.hi[j] - x.p.lo[j]; };
    for (unsigned j = 1; j < F11_STATIONS; ++j)
        if (width(j) > width(t.anchor))
            t.anchor = j;

    // Eliminate the widest motor using d_anchor = -sum(d_other_motors).
    // Its actual travel remains a constraint. All other effectors keep
    // their own coordinates, including surfaces with arbitrary cross-gain.
    auto& anchor = t.region.constraint[anchor_band];
    anchor.lower = x.p.lo[t.anchor] - x.start[t.anchor];
    anchor.upper = x.p.hi[t.anchor] - x.start[t.anchor];
    auto& support = t.region.constraint[lift_band];
    for (unsigned k = 0; k < variables; ++k) {
        const unsigned j = k < t.anchor ? k : k + 1u;
        t.index[k] = j;
        auto& box = t.region.constraint[k];
        box.a[k] = 1.;
        const double stroke = width(j);
        if (stroke == 0.)
            continue;
        t.stroke[k] = stroke;
        box.lower = (x.p.lo[j] - x.start[j]) / stroke;
        box.upper = (x.p.hi[j] - x.start[j]) / stroke;
        const bool motor = j < F11_STATIONS;
        if (motor) {
            anchor.a[k] = -stroke;
            support.a[k] = (x.up[j] - x.up[t.anchor]) * stroke;
            support.upper += std::abs(support.a[k]);
        }
        for (unsigned i = 0; i < 3u; ++i) {
            const auto& row = x.p.b[i + 1u];
            t.moment[i][k] = (row[j] - (motor ? row[t.anchor] : 0.)) * stroke;
        }
    }
    // Each coordinate lies in [-1,1]. The unused upper face is thus
    // redundant. Do not spend a second rounding allowance on the floor.
    support.lower = std::clamp(x.minimum - lift(x.up, x.start), -support.upper, 0.);
    return t;
}

struct Slice {
    Solver::Region region{};
    Solver::Direction objective{};
    std::array<unsigned, 2> dependent{variables, variables};
};

// Substitute the two held moment rows before solving inequalities.
// For example, d2 = -epsilon*d1 with d2 >= 0 forbids d1 > 0 even if
// epsilon is smaller than the simplex pivot threshold. After elimination
// the surviving band is scaled by its own largest coefficient.
Slice hold_other_moments(const Travel& t, unsigned axis) noexcept
{
    Slice s{.region = t.region, .objective = t.moment[axis]};
    auto& bands = s.region.constraint;
    for (unsigned i = 0; i < 2u; ++i)
        bands[hold_band + i].a = t.moment[(axis + i + 1u) % 3u];
    for (unsigned i = 0; i < 2u; ++i) {
        auto& equation = bands[hold_band + i];
        unsigned pivot = 0;
        for (unsigned j = 1; j < variables; ++j)
            if (std::abs(equation.a[j]) > std::abs(equation.a[pivot]))
                pivot = j;
        const double divisor = equation.a[pivot];
        if (divisor == 0.)
            continue; // a locked or redundant row
        s.dependent[i] = pivot;
        equation.a[pivot] = 0.;
        for (double& value : equation.a)
            value /= -divisor;
        const auto substitute = [&](Solver::Direction& row) {
            const double factor = row[pivot];
            row[pivot] = 0.;
            for (unsigned j = 0; j < variables; ++j)
                row[j] += factor * equation.a[j];
        };
        substitute(s.objective);
        for (unsigned k = anchor_band; k < bands.size(); ++k)
            if (k != hold_band + i)
                substitute(bands[k].a);
        // The solved coordinate must still fit its exact movement box.
        // Any earlier substitution is updated by the second elimination.
        equation.lower = bands[pivot].lower;
        equation.upper = bands[pivot].upper;
        bands[pivot].lower = bands[pivot].upper = 0.;
    }
    return s;
}

bool place(Input x, unsigned j, double value, EffectorValues& command) noexcept
{
    const double tolerance = j < F11_STATIONS ? force_tolerance : 1.e-11;
    if (!(value >= x.p.lo[j] - tolerance && value <= x.p.hi[j] + tolerance))
        return false;
    command[j] = std::clamp(value, x.p.lo[j], x.p.hi[j]);
    return true;
}

bool reconstruct(Input x, const Travel& t, const Solver::Direction& shift,
                 EffectorValues& command) noexcept
{
    double moved = 0.;
    for (unsigned k = 0; k < variables; ++k) {
        const unsigned j = t.index[k];
        if (!place(x, j, x.start[j] + t.stroke[k] * shift[k], command))
            return false;
        if (j < F11_STATIONS)
            moved += command[j] - x.start[j];
    }
    return place(x, t.anchor, x.start[t.anchor] - moved, command) &&
           lift(x.up, command) + force_tolerance >= x.minimum;
}

// Check the original four physical rows again after rounding to the box.
// Only the selected row may change, and only in the requested sense.
bool certify(Input x, unsigned row, double sign, AxisEndpoint& point) noexcept
{
    for (unsigned i = 0; i < 4u; ++i) {
        double delta = 0., before = 0., after = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
            const double coefficient = x.p.b[i][j];
            delta += coefficient * (point.command[j] - x.start[j]);
            before += coefficient * x.start[j];
            after += coefficient * point.command[j];
        }
        const double tolerance = i ? moment_tolerance : force_tolerance;
        if (!(std::abs((after - before) - delta) <= tolerance))
            return false;
        if (i == row)
            point.available_nm = sign * delta;
        else if (!(std::abs(delta) <= tolerance && std::abs(after - before) <= tolerance))
            return false;
    }
    if (!(point.available_nm >= -moment_tolerance &&
          point.available_nm <= point.upper_nm + moment_tolerance &&
          point.upper_nm - point.available_nm <= gap_tolerance))
        return false;
    if (point.available_nm <= 0.) {
        point.command = x.start;
        point.available_nm = 0.;
    }
    point.upper_nm = std::max(point.available_nm, point.upper_nm);
    return true;
}

bool endpoint(Input x, const Travel& t, Slice& slice, unsigned axis, double sign,
              AxisEndpoint& point) noexcept
{
    const auto& arm = slice.objective;
    double scale = 0.;
    for (double value : arm)
        scale = std::max(scale, std::abs(value));
    if (scale == 0.) {
        point.command = x.start; // no moment change can survive fixed collective
        return true;
    }
    for (unsigned k = 0; k < variables; ++k)
        slice.region.gain[k] = sign * arm[k] / scale;
    const auto solution = Solver::maximize(slice.region);
    if (!solution)
        return false;
    auto shift = solution->shift;
    for (unsigned i = 0; i < 2u; ++i) {
        const unsigned j = slice.dependent[i];
        if (j < variables) {
            const auto& expression = slice.region.constraint[hold_band + i].a;
            shift[j] = std::inner_product(expression.begin(), expression.end(),
                                          solution->shift.begin(), 0.);
        }
    }
    if (!reconstruct(x, t, shift, point.command))
        return false;
    point.upper_nm = scale * solution->upper_gain;
    point.pivots = solution->pivots;
    return certify(x, axis + 1u, sign, point);
}
} // namespace

std::optional<AxisReserve> axis_reserve(const F11Problem& problem, const EffectorValues& allocated,
                                        const StationValues& up, double minimum_up_n) noexcept
{
    const Input x{problem, allocated, up, minimum_up_n};
    if (!valid(x))
        return std::nullopt;
    const auto t = reduce(x);
    AxisReserve result{};
    for (unsigned axis = 0; axis < 3u; ++axis) {
        auto slice = hold_other_moments(t, axis);
        if (!endpoint(x, t, slice, axis, -1., result.negative[axis]) ||
            !endpoint(x, t, slice, axis, 1., result.positive[axis]))
            return std::nullopt;
    }
    return result;
}
} // namespace opentriplex
