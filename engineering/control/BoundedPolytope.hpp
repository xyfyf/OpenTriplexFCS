// SPDX-License-Identifier: GPL-3.0-or-later
// 有界增量线性规划 / Fixed-size simplex from a feasible origin.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

namespace opentriplex::balance
{
// The first band for each coordinate gives its individual limits.
// Every remaining band may describe a slab or an exact equality at zero.
// The caller reconstructs and verifies the physical witness and dual gap.
template <unsigned variables, unsigned bands> class BoundedPolytope
{
    static_assert(variables > 0 && bands >= variables);

  public:
    using Direction = std::array<double, variables>;
    struct Band {
        Direction a{};
        double lower{}, upper{};
    };
    struct Region {
        std::array<Band, bands> constraint{};
        Direction gain{};
    };
    struct Optimum {
        Direction shift{};
        double upper_gain{};
        unsigned pivots{};
    };

  private:
    inline static constexpr unsigned columns = variables * 2u; // positive and negative parts
    inline static constexpr unsigned rows = bands * 2u;        // upper and lower faces
    inline static constexpr unsigned pivot_limit = 96u;
    inline static constexpr double pivot_epsilon = 1.e-12;
    inline static constexpr double roundoff = 1.e-8;

    using Row = std::array<double, columns>;
    using Column = std::array<double, rows>;

    // One row represents a basic variable b_i - sum(D_ij * nonbasic_j).
    // Only nonbasic columns need storage. Ids >= columns identify slacks.
    struct Dictionary {
        std::array<Row, rows> matrix{};
        Column rhs{};
        std::array<unsigned, rows> basic{};
        std::array<unsigned, columns> free{};
        Row gain{};
    };

    static double scale(const Direction& a) noexcept
    {
        double largest = 0.;
        for (double coefficient : a)
            largest = std::max(largest, std::abs(coefficient));
        return largest == 0. ? 1. : largest;
    }

    static bool initialize(const Region& region, Dictionary& t) noexcept
    {
        for (unsigned i = 0; i < bands; ++i) {
            const auto& band = region.constraint[i];
            if (!(band.lower <= 0. && band.upper >= 0.))
                return false;
            if (i < variables)
                for (unsigned j = 0; j < variables; ++j)
                    if (band.a[j] != (i == j ? 1. : 0.))
                        return false; // residual prices require the actual coordinate box
            const double norm = scale(band.a);
            // A shift can enter with either sign. A negative part reverses
            // the coefficient, as does the opposite face of the same band.
            const unsigned hi = 2u * i, lo = hi + 1u;
            t.rhs[hi] = band.upper / norm;
            t.rhs[lo] = -band.lower / norm;
            if (!std::isfinite(t.rhs[hi]) || !std::isfinite(t.rhs[lo]))
                return false;
            for (unsigned j = 0; j < variables; ++j) {
                const double coefficient = band.a[j] / norm;
                if (!std::isfinite(coefficient))
                    return false;
                t.matrix[hi][j] = t.matrix[lo][j + variables] = coefficient;
                t.matrix[lo][j] = t.matrix[hi][j + variables] = -coefficient;
            }
        }
        for (unsigned j = 0; j < variables; ++j) {
            // Omit the impossible sign at a stop. Leaving a zero-width
            // variable in the basis can force needless degenerate pivots.
            const auto& box = region.constraint[j];
            if (box.upper == 0.) {
                for (auto& row : t.matrix)
                    row[j] = 0.;
            } else
                t.gain[j] = region.gain[j];
            if (box.lower == 0.) {
                for (auto& row : t.matrix)
                    row[j + variables] = 0.;
            } else
                t.gain[j + variables] = -region.gain[j];
        }
        for (unsigned i = 0; i < rows; ++i)
            t.basic[i] = columns + i;
        for (unsigned j = 0; j < columns; ++j)
            t.free[j] = j;
        return true;
    }

    static unsigned entering(const Dictionary& t) noexcept
    {
        // Bland's rule makes coincident motor and surface bounds deterministic.
        unsigned next = columns;
        for (unsigned j = 0; j < columns; ++j)
            if (t.gain[j] > pivot_epsilon && (next == columns || t.free[j] < t.free[next]))
                next = j;
        return next;
    }

    static unsigned leaving(const Dictionary& t, unsigned column) noexcept
    {
        unsigned next = rows;
        double shortest = std::numeric_limits<double>::infinity();
        for (unsigned i = 0; i < rows; ++i) {
            const double slope = t.matrix[i][column];
            if (!(slope > pivot_epsilon))
                continue;
            const double distance = t.rhs[i] / slope;
            if (distance < shortest ||
                (distance == shortest && next < rows && t.basic[i] < t.basic[next])) {
                shortest = distance;
                next = i;
            }
        }
        return next;
    }

    static void eliminate(Row& row, unsigned column, const Row& pivot) noexcept
    {
        const double coefficient = row[column];
        row[column] = 0.;
        for (unsigned j = 0; j < columns; ++j)
            row[j] -= coefficient * pivot[j];
    }

    static bool exchange(Dictionary& t, unsigned row, unsigned column) noexcept
    {
        auto& pivot = t.matrix[row];
        const double divisor = pivot[column];
        t.rhs[row] /= divisor;
        if (!std::isfinite(t.rhs[row]))
            return false;
        pivot[column] = 1.;
        for (auto& coefficient : pivot)
            coefficient /= divisor;
        for (unsigned i = 0; i < rows; ++i) {
            if (i == row)
                continue;
            const double remaining = t.rhs[i] - t.matrix[i][column] * t.rhs[row];
            if (!(remaining >= -roundoff && std::isfinite(remaining)))
                return false;
            t.rhs[i] = std::max(0., remaining);
            eliminate(t.matrix[i], column, pivot);
        }
        eliminate(t.gain, column, pivot);
        std::swap(t.basic[row], t.free[column]);
        return true;
    }

    // 从原问题重建上界。Every nonnegative combination of the original
    // inequalities is an upper bound on its own direction. Price any
    // leftover coefficient over its original interval. This remains
    // an upper bound even if a nearly parallel face perturbs the multipliers.
    static std::optional<double> upper_gain(const Region& region, const Dictionary& t) noexcept
    {
        Column price{};
        for (unsigned j = 0; j < columns; ++j) {
            if (!std::isfinite(t.gain[j]))
                return std::nullopt;
            if (t.free[j] >= columns)
                price[t.free[j] - columns] = std::max(0., -t.gain[j]);
        }
        auto remainder = region.gain;
        double bound = 0.;
        for (unsigned i = 0; i < bands; ++i) {
            const auto& band = region.constraint[i];
            const double norm = scale(band.a);
            const double hi = price[2u * i], lo = price[2u * i + 1u];
            bound += hi * (band.upper / norm) - lo * (band.lower / norm);
            for (unsigned j = 0; j < variables; ++j)
                remainder[j] -= (hi - lo) * (band.a[j] / norm);
        }
        for (unsigned j = 0; j < variables; ++j) {
            const auto& box = region.constraint[j];
            bound += remainder[j] * (remainder[j] < 0. ? box.lower : box.upper);
        }
        if (!(std::isfinite(bound) && bound >= 0.))
            return std::nullopt;
        return bound;
    }

  public:
    [[nodiscard]] static std::optional<Optimum> maximize(const Region& region) noexcept
    {
        Dictionary t{};
        if (!initialize(region, t))
            return std::nullopt;
        Optimum result{};
        while (true) {
            const unsigned column = entering(t);
            if (column == columns)
                break;
            if (result.pivots == pivot_limit)
                return std::nullopt;
            const unsigned row = leaving(t, column);
            if (row == rows || !exchange(t, row, column))
                return std::nullopt;
            ++result.pivots;
        }
        const auto bound = upper_gain(region, t);
        if (!bound)
            return std::nullopt;
        result.upper_gain = *bound;
        for (unsigned i = 0; i < rows; ++i) {
            const unsigned index = t.basic[i];
            if (index < variables)
                result.shift[index] += t.rhs[i];
            else if (index < columns)
                result.shift[index - variables] -= t.rhs[i];
        }
        return result;
    }
};
} // namespace opentriplex::balance
