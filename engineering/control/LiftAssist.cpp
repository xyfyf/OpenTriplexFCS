// SPDX-License-Identifier: GPL-3.0-or-later
#include "LiftAssist.hpp"
#include "../../runtime/src/tilt_internal.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace opentriplex
{
double assist_power(double force) noexcept
{
    // Two equal drives. Synthetic 15% interference penalty.
    const double ratio = force / 8000.;
    return 460. * ratio * std::sqrt(ratio);
}

namespace
{
// With two stations off the four surviving thrusts must satisfy four
// independent equilibrium equations. A singular system gets no credit.
bool four_remaining(unsigned mask, double force, StationValues& solution) noexcept
{
    unsigned index[4]{}, n{};
    double a[4][5]{};
    for (unsigned j = 0; j < 6; ++j) {
        if (mask & (1u << j))
            continue;
        index[n] = j;
        a[0][n] = 1.;
        a[1][n] = -station_y[j];
        a[2][n] = station_x[j];
        a[3][n] = reaction[j];
        ++n;
    }
    a[0][4] = force;
    for (unsigned k = 0; k < 4; ++k) {
        unsigned pivot = k;
        for (unsigned i = k+1; i < 4; ++i)
            if (std::abs(a[i][k]) > std::abs(a[pivot][k]))
                pivot = i;
        if (std::abs(a[pivot][k]) < 1.e-9)
            return false;
        std::swap(a[k], a[pivot]);
        const double d = a[k][k];
        for (unsigned j = k; j <= 4; ++j)
            a[k][j] /= d;
        for (unsigned i = 0; i < 4; ++i) {
            if (i == k)
                continue;
            const double scale = a[i][k];
            for (unsigned j = k; j <= 4; ++j)
                a[i][j] -= scale*a[k][j];
        }
    }
    for (unsigned j = 0; j < 4; ++j)
        solution[index[j]] = a[j][4];
    return true;
}
} // namespace

AssistedTrim assisted_trim(double mass, unsigned mask, double assist) noexcept
{
    if (!(mass >= 1600. && mass <= 3000. && assist >= 0. && assist <= assist_rating_n) ||
        !mask || mask >= 64u || std::popcount(mask) > 2)
        return {};
    AssistedTrim r{};
    const double load = mass*F11_G - assist;
    if (std::has_single_bit(mask)) {
        F11Hover h{};
        if (!f11_hover(mass, 0., 0., mask, 7000., &h))
            return {};
        for (unsigned j = 0; j < 6; ++j)
            r.station_n[j] = h.thrust[j]*load/(mass*F11_G);
    } else if (!four_remaining(mask, load, r.station_n))
        return {};

    double up = assist, roll{}, pitch{}, yaw{};
    r.power_kw = assist_power(assist);
    for (unsigned j = 0; j < 6; ++j) {
        const double t = r.station_n[j];
        if (!(t >= 0.) || ((mask & (1u << j)) && t != 0.))
            return {};
        r.peak_n = std::max(r.peak_n, t);
        up += t;
        roll -= t*station_y[j];
        pitch += t*station_x[j];
        yaw += t*reaction[j];
        const double ratio = t/4000.;
        r.power_kw += 200.*ratio*std::sqrt(ratio);
    }
    r.balanced = std::abs(up-mass*F11_G) < 1.e-5 && std::abs(roll) < 1.e-5 &&
                 std::abs(pitch) < 1.e-5 && std::abs(yaw) < 1.e-5;
    return r;
}
} // namespace opentriplex
