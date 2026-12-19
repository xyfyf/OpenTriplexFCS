// SPDX-License-Identifier: GPL-3.0-or-later
// 固定翼局部剩余功率 / Frozen-condition, wing-borne energy balance.
#pragma once
#include <optional>

namespace opentriplex
{
struct PowerEnvelopeInput {
    double mass_kg{}, density_kg_m3{}, tas_mps{}, bank_rad{};
    // Signed propulsion force projected on the 3-D air-velocity vector.
    // With v = ground velocity - wind, the projection is F.v / |v|.
    // A ground-track force interval cannot in general be converted by
    // multiplying its endpoints by the cosine of the crab angle.
    double minimum_air_force_n{}, maximum_air_force_n{};
    double tas_rate_mps2{};    // planned d|v|/dt, zero for constant TAS
    double axial_fraction{1.}; // forward body-axis airspeed / TAS = cos(alpha) cos(beta)
};

struct PowerEnvelope {
    double required_cl{}, lift_ratio{}, minimum_tas_mps{};
    // Fields below are usable only when lift_available is true.
    double drag_n{};
    double minimum_excess_w{}, maximum_excess_w{}; // (air force - drag) * TAS
    double kinetic_w{};                            // mass * TAS * planned TAS rate
    double minimum_climb_mps{}, maximum_climb_mps{};
    double minimum_level_accel_mps2{}, maximum_level_accel_mps2{};
    bool lift_available{};
    // Level, descent and climb refer to the air mass at the planned TAS rate.
    bool level_possible{}, descent_required{}, climb_required{};
};

// Coordinated, shallow flight with no normal acceleration in the vertical
// plane. Lift carries weight at the given bank. Ignore rotor normal force,
// wind gradients, propulsive efficiency and transient aerodynamic effects.
// Climb rates are signed excess-power equivalents, positive up. Intersect
// with actual flight-path limits before use. For uniform NED wind,
// ground climb = air climb - wind.down. These watts are mechanical power
// delivered along the air path, not motor shaft or battery power.
//
// Domain: 1600..3000 kg, density 0.7..1.5 kg/m^3, TAS 1..180 m/s,
// |bank| <= 0.70 rad, |TAS rate| <= 8 m/s^2, axial fraction 0.70..1,
// ordered air-force bounds within +/-42000 N. Invalid inputs return
// nullopt. Insufficient lift returns only the first three diagnostics.
[[nodiscard]] std::optional<PowerEnvelope> power_envelope(const PowerEnvelopeInput& input) noexcept;
} // namespace opentriplex
