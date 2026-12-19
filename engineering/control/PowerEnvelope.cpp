// SPDX-License-Identifier: GPL-3.0-or-later
// 航迹功率按相对空气速度计算，动压沿用机身轴向空速约定。
#include "PowerEnvelope.hpp"
#include "wing_internal.h"
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double maximum_force_n = 42000.; // six 7000 N stations
constexpr double zero_lift_cd = .04;
constexpr double induced_factor = .065;
constexpr double body_drag_area_m2 = .95;

bool valid(const PowerEnvelopeInput& x) noexcept
{
    using wing::bounded;
    using wing::ok;
    return ok(x.mass_kg, 1600., 3000.) && ok(x.density_kg_m3, .7, 1.5) && ok(x.tas_mps, 1., 180.) &&
           bounded(x.bank_rad, .70) && bounded(x.minimum_air_force_n, maximum_force_n) &&
           bounded(x.maximum_air_force_n, maximum_force_n) &&
           x.minimum_air_force_n <= x.maximum_air_force_n && bounded(x.tas_rate_mps2, 8.) &&
           ok(x.axial_fraction, .70, 1.);
}
} // namespace

std::optional<PowerEnvelope> power_envelope(const PowerEnvelopeInput& x) noexcept
{
    if (!valid(x))
        return std::nullopt;
    const double weight_n = x.mass_kg * wing::g;
    const double bank_cos = std::cos(x.bank_rad);
    const double axial_mps = x.tas_mps * x.axial_fraction;
    const double pressure_area_n = .5 * x.density_kg_m3 * axial_mps * axial_mps * wing::area;
    PowerEnvelope result{};
    result.required_cl = weight_n / (pressure_area_n * bank_cos);
    result.lift_ratio = wing::cl_limit / result.required_cl;
    // Match the wing-load reserve for available lift, not the separate
    // speed director's target margin. Apply bank and axial loss once.
    const double lift_factor = .5 * x.density_kg_m3 * wing::area * wing::cl_limit * bank_cos;
    result.minimum_tas_mps =
        std::sqrt(wing::lift_margin * weight_n / lift_factor) / x.axial_fraction;
    result.lift_available = x.tas_mps >= result.minimum_tas_mps;
    if (!result.lift_available)
        return result; // do not extrapolate the drag polar through loss of wing support

    // Match the forward feed-forward model in tilt_law11.cpp. The
    // fuselage contribution is an area, not another wing coefficient.
    const double cd = zero_lift_cd + induced_factor * result.required_cl * result.required_cl;
    result.drag_n = pressure_area_n * (cd + body_drag_area_m2 / wing::area);
    const double low_n = x.minimum_air_force_n - result.drag_n;
    const double high_n = x.maximum_air_force_n - result.drag_n;
    result.minimum_excess_w = low_n * x.tas_mps;
    result.maximum_excess_w = high_n * x.tas_mps;
    result.minimum_level_accel_mps2 = low_n / x.mass_kg;
    result.maximum_level_accel_mps2 = high_n / x.mass_kg;

    // (F - D) V = m V dV/dt + m g dh_air/dt. Compare forces before
    // scaling so a singleton at exact trim stays exactly level.
    const double accelerating_n = x.mass_kg * x.tas_rate_mps2;
    const double trim_n = result.drag_n + accelerating_n;
    result.kinetic_w = accelerating_n * x.tas_mps;
    result.minimum_climb_mps = (x.minimum_air_force_n - trim_n) * x.tas_mps / weight_n;
    result.maximum_climb_mps = (x.maximum_air_force_n - trim_n) * x.tas_mps / weight_n;
    result.descent_required = x.maximum_air_force_n < trim_n;
    result.climb_required = x.minimum_air_force_n > trim_n;
    result.level_possible = !result.descent_required && !result.climb_required;
    return result;
}
} // namespace opentriplex
