// SPDX-License-Identifier: GPL-3.0-or-later
// 总推力固定。单轴余量与三轴同步力矩增量共用同一组效应器约束。
#include "AxisReserve.hpp"
#include "BoundedPolytope.hpp"
#include "MomentRay.hpp"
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
    unsigned lead{};
    MomentVector request{};
};

// Follow one line in moment space. The largest request component k is
// the objective. For each other axis i, enforce v[k] dM[i] - v[i] dM[k]
// = 0. Form the cross product before multiplying by stroke, avoiding a
// division by a small secondary component. A zero request holds that axis.
Solver::Direction proportional_row(Input x, const Travel& t, unsigned lead, unsigned other,
                                   const MomentVector& v) noexcept
{
    if (v[other] == 0.)
        return t.moment[other];
    const auto coefficient = [&](unsigned j) {
        return v[lead] * x.p.b[other + 1u][j] - v[other] * x.p.b[lead + 1u][j];
    };
    Solver::Direction row{};
    const double common = coefficient(t.anchor);
    for (unsigned k = 0; k < variables; ++k) {
        const unsigned j = t.index[k];
        row[k] = (coefficient(j) - (j < F11_STATIONS ? common : 0.)) * t.stroke[k];
    }
    return row;
}

// Substitute the two proportionality rows before solving inequalities.
// For example, d2 = -epsilon*d1 with d2 >= 0 forbids d1 > 0 even if
// epsilon is smaller than the simplex pivot threshold. After elimination
// the surviving band is scaled by its own largest coefficient.
Slice along_line(Input x, const Travel& t, unsigned lead, const MomentVector& request) noexcept
{
    Slice s{.region = t.region, .objective = t.moment[lead], .lead = lead, .request = request};
    auto& bands = s.region.constraint;
    for (unsigned i = 0; i < 2u; ++i)
        bands[hold_band + i].a = proportional_row(x, t, lead, (lead + i + 1u) % 3u, request);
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
// Check proportionality and the upper-bound gap in N m, even when the
// requested moment magnitudes differ by many orders of magnitude.
bool certify(Input x, const Slice& slice, double sign, AxisEndpoint& point) noexcept
{
    MomentVector change{}, rebuilt{};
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
        if (i) {
            change[i - 1u] = delta;
            rebuilt[i - 1u] = after - before;
        } else if (!(std::abs(delta) <= tolerance && std::abs(after - before) <= tolerance))
            return false;
    }
    const double scale = change[slice.lead] / slice.request[slice.lead];
    for (unsigned i = 0; i < 3u; ++i) {
        const double expected = scale * slice.request[i];
        if (!(std::abs(change[i] - expected) <= moment_tolerance &&
              std::abs(rebuilt[i] - expected) <= moment_tolerance))
            return false;
    }
    point.available_nm = sign * change[slice.lead];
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

bool endpoint(Input x, const Travel& t, Slice& slice, double sign, AxisEndpoint& point) noexcept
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
    return certify(x, slice, sign, point);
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
        MomentVector unit{};
        unit[axis] = 1.;
        auto slice = along_line(x, t, axis, unit);
        if (!endpoint(x, t, slice, -1., result.negative[axis]) ||
            !endpoint(x, t, slice, 1., result.positive[axis]))
            return std::nullopt;
    }
    return result;
}

std::optional<MomentRay> moment_ray(const F11Problem& problem, const EffectorValues& allocated,
                                    const StationValues& up, double minimum_up_n,
                                    const MomentVector& requested_nm) noexcept
{
    const Input x{problem, allocated, up, minimum_up_n};
    if (!valid(x))
        return std::nullopt;
    unsigned lead = 0;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(std::abs(requested_nm[i]) <= 100000.))
            return std::nullopt;
        if (std::abs(requested_nm[i]) > std::abs(requested_nm[lead]))
            lead = i;
    }
    const double magnitude = std::abs(requested_nm[lead]);
    if (magnitude < .01)
        return std::nullopt;
    const auto t = reduce(x);
    // An unavailable component rules out every positive multiplier,
    // even when a requested minor component is too small for its cross
    // product with an actuator coefficient to survive rounding.
    for (unsigned i = 0; i < 3u; ++i)
        if (requested_nm[i] != 0. && t.moment[i] == Solver::Direction{})
            return MomentRay{.command = allocated};
    auto slice = along_line(x, t, lead, requested_nm);
    AxisEndpoint result{};
    if (!endpoint(x, t, slice, std::copysign(1., requested_nm[lead]), result))
        return std::nullopt;
    return MomentRay{result.command, result.available_nm / magnitude, result.upper_nm / magnitude,
                     result.pivots};
}
} // namespace opentriplex
