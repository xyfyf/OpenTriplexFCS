// SPDX-License-Identifier: GPL-3.0-or-later
// 固定四行已实现载荷，只在六电机余量中寻找更大的投影分力。
#include "MomentReserve.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr unsigned rows = 4;
constexpr double pivot_floor = 1.e-11; // after centering and scaling each moment row
constexpr double station_tolerance_n = 1.e-9;
constexpr double load_tolerance = 1.e-8; // N or N m, applied to the original rows
constexpr double gap_tolerance_n = 1.e-8;
using Weights = std::array<double, rows>;
using Columns = std::array<unsigned, rows>;

struct Equation {
    StationValues a{};
    Weights mix{}; // combination of input equations, retained for the dual bound
};
using Matrix = std::array<Equation, rows>;

struct Inputs {
    const F11Problem& p;
    const StationValues& start;
    const StationValues& projection;
};

bool validate(Inputs x, unsigned& movable) noexcept
{
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        if (!(0. <= x.p.lo[j] && x.p.lo[j] <= x.start[j] && x.start[j] <= x.p.hi[j] &&
              x.p.hi[j] <= 7000. && std::abs(x.projection[j]) <= 1. && x.p.b[0][j] == 1.))
            return false;
        for (unsigned i = 1; i < rows; ++i)
            if (!(std::abs(x.p.b[i][j]) <= 3.e5)) // same coefficient domain as f11_allocate
                return false;
        if (x.p.lo[j] != x.p.hi[j])
            movable |= 1u << j;
    }
    return true;
}

Matrix centered(Inputs x, unsigned movable, unsigned anchor) noexcept
{
    Matrix matrix{};
    // Work in changes about the achieved split. Since sum(delta) = 0,
    // a common lever arm contributes no moment change. Remove it before
    // scaling so even a small independent moment row remains visible.
    for (unsigned i = 0; i < rows; ++i) {
        auto& row = matrix[i];
        row.mix[i] = 1.;
        const double offset = i ? x.p.b[i][anchor] : 0.;
        double scale = 0.;
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            if (!(movable & (1u << j)))
                continue;
            row.a[j] = x.p.b[i][j] - offset;
            scale = std::max(scale, std::abs(row.a[j]));
        }
        if (scale > 0.)
            for (double& coefficient : row.a)
                coefficient /= scale;
    }
    return matrix;
}

void pivot(Matrix& a, unsigned k, unsigned source, unsigned column) noexcept
{
    std::swap(a[k], a[source]);
    const double divisor = a[k].a[column];
    for (double& value : a[k].a)
        value /= divisor;
    for (double& value : a[k].mix)
        value /= divisor;
    for (unsigned i = 0; i < rows; ++i) {
        if (i == k)
            continue;
        const double factor = a[i].a[column];
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            a[i].a[j] -= factor * a[k].a[j];
        for (unsigned j = 0; j < rows; ++j)
            a[i].mix[j] -= factor * a[k].mix[j];
    }
}

// Reject a numerically ambiguous row instead of dropping an equality.
std::optional<unsigned> rank_of(Matrix a, unsigned movable) noexcept
{
    if (!movable)
        return 0u;
    // Row zero is independent by construction. The anchor column is
    // exactly one there and exactly zero in every centered moment row.
    for (unsigned k = 1; k < rows; ++k) {
        unsigned source = k, column = 0;
        double largest = 0.;
        for (unsigned i = k; i < rows; ++i)
            for (unsigned j = 0; j < F11_STATIONS; ++j) {
                const double size = std::abs(a[i].a[j]);
                if (size > largest) {
                    largest = size;
                    source = i;
                    column = j;
                }
            }
        if (largest == 0.)
            return k;
        if (largest < pivot_floor)
            return std::nullopt;
        pivot(a, k, source, column);
    }
    return rows;
}

bool consistent_rank(Inputs x, unsigned movable, unsigned anchor, unsigned rank) noexcept
{
    if (rank == rows || rank == static_cast<unsigned>(std::popcount(movable)))
        return true;
    // A large common arm can swallow a small independent difference
    // during subtraction. Confirm any rank loss using each other origin.
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (j != anchor && (movable & (1u << j)) &&
            rank_of(centered(x, movable, j), movable) != rank)
            return false;
    return true;
}

bool reduce_basis(Matrix& a, unsigned mask, Columns& free) noexcept
{
    unsigned k = 0;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        if (!(mask & (1u << j)))
            continue;
        unsigned source = k;
        for (unsigned i = k + 1u; i < rows; ++i)
            if (std::abs(a[i].a[j]) > std::abs(a[source].a[j]))
                source = i;
        if (std::abs(a[source].a[j]) < pivot_floor)
            return false;
        free[k] = j;
        pivot(a, k, source, j);
        ++k;
    }
    return true;
}

// Independent upper bound on the gain. For any row prices y and any
// feasible change d, c.d = (c - A^T y).d. Maximize that latter linear
// form over the original box, without trusting any computed vertex.
double gain_bound(Inputs x, const Matrix& original, const Matrix& reduced, const Columns& free,
                  unsigned rank) noexcept
{
    Weights price{};
    for (unsigned i = 0; i < rank; ++i)
        for (unsigned k = 0; k < rows; ++k)
            price[k] += x.projection[free[i]] * reduced[i].mix[k];
    double bound = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double low = x.p.lo[j] - x.start[j], high = x.p.hi[j] - x.start[j];
        double cost = x.projection[j], size = std::abs(cost);
        for (unsigned i = 0; i < rows; ++i) {
            const double term = price[i] * original[i].a[j];
            cost -= term;
            size += std::abs(term);
        }
        const double roundoff = 32. * std::numeric_limits<double>::epsilon() * size;
        bound += std::max(cost * low, cost * high) + roundoff * std::max(-low, high);
    }
    return bound;
}

bool preserves_loads(Inputs x, const Matrix& original, const StationValues& thrust) noexcept
{
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (!(x.p.lo[j] <= thrust[j] && thrust[j] <= x.p.hi[j]))
            return false;
    for (unsigned i = 0; i < rows; ++i) {
        double before = 0., after = 0., change = 0., scaled = 0.;
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            const double delta = thrust[j] - x.start[j];
            before += x.p.b[i][j] * x.start[j];
            after += x.p.b[i][j] * thrust[j];
            change += x.p.b[i][j] * delta;
            scaled += original[i].a[j] * delta;
        }
        if (!(std::abs(after - before) <= load_tolerance && std::abs(change) <= load_tolerance &&
              std::abs(scaled) <= load_tolerance))
            return false;
    }
    return true;
}

bool vertex(Inputs x, const Matrix& reduced, const Columns& free, unsigned fixed, unsigned upper,
            unsigned rank, StationValues& trial) noexcept
{
    trial = x.start;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (fixed & (1u << j))
            trial[j] = upper & (1u << j) ? x.p.hi[j] : x.p.lo[j];
    for (unsigned i = 0; i < rank; ++i) {
        double delta = 0.;
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            if (fixed & (1u << j))
                delta -= reduced[i].a[j] * (trial[j] - x.start[j]);
        const unsigned index = free[i];
        const double value = x.start[index] + delta;
        if (!(value >= x.p.lo[index] - station_tolerance_n &&
              value <= x.p.hi[index] + station_tolerance_n))
            return false;
        trial[index] = std::clamp(value, x.p.lo[index], x.p.hi[index]);
    }
    return true;
}
} // namespace

std::optional<MomentReserve> moment_reserve(const F11Problem& problem,
                                            const StationValues& allocated_n,
                                            const StationValues& projection) noexcept
{
    Inputs x{problem, allocated_n, projection};
    unsigned movable = 0;
    if (!validate(x, movable))
        return std::nullopt;
    const unsigned anchor = movable ? static_cast<unsigned>(std::countr_zero(movable)) : 0u;
    const auto original = centered(x, movable, anchor);
    const auto rank = rank_of(original, movable);
    if (!rank || !consistent_rank(x, movable, anchor, *rank))
        return std::nullopt;
    const auto force = [&](const StationValues& t) {
        return std::inner_product(projection.begin(), projection.end(), t.begin(), 0.);
    };
    const double baseline = force(allocated_n);
    double absolute_force = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        absolute_force += std::abs(projection[j]) * problem.hi[j];
    const double tie = 16. * std::numeric_limits<double>::epsilon() * absolute_force;
    MomentReserve result{allocated_n, baseline, baseline, *rank, 0u};
    double upper_gain = std::numeric_limits<double>::infinity();
    bool found = false;
    // Choose r independent columns, pin every other movable station
    // to a stop. C(6,r) * 2^(6-r) is at most 240 for r = 0..4.
    for (unsigned mask = 0; mask < (1u << F11_STATIONS); ++mask) {
        if ((mask & ~movable) || static_cast<unsigned>(std::popcount(mask)) != *rank)
            continue;
        Matrix reduced = original;
        Columns free{};
        if (!reduce_basis(reduced, mask, free))
            continue;
        upper_gain = std::min(upper_gain, gain_bound(x, original, reduced, free, *rank));
        const unsigned fixed = movable ^ mask;
        for (unsigned high = fixed;; high = (high - 1u) & fixed) {
            ++result.evaluations;
            StationValues trial{};
            if (vertex(x, reduced, free, fixed, high, *rank, trial) &&
                preserves_loads(x, original, trial)) {
                found = true;
                const double up = force(trial);
                if (up > result.peak_up_n + tie) {
                    result.peak_n = trial;
                    result.peak_up_n = up;
                }
            }
            if (!high)
                break;
        }
    }
    // Singular bases may be skipped only when a valid witness closes
    // the independently computed objective bound.
    const double gain = result.peak_up_n - baseline;
    if (!found || !preserves_loads(x, original, result.peak_n) ||
        !(std::abs(upper_gain - gain) <= gap_tolerance_n))
        return std::nullopt;
    return result;
}
} // namespace opentriplex
