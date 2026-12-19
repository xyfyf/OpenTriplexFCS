// SPDX-License-Identifier: GPL-3.0-or-later
// Derive the return interlock from observations before and after the
// director. Both paths use the same lane and previous committed limits.
#include "Reload.hpp"
#include "RotorSupport.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>

namespace opentriplex
{
bool same_reload_observation(const OtReloadReport& r, const OtReloadReport& measured) noexcept
{
    constexpr unsigned decisions =
        OT_RELOAD_PEER | OT_RELOAD_RELEASE | OT_RELOAD_COMMAND_LIMIT | OT_RELOAD_PAIRED;
    return valid_reload_report(r) && (r.flags & ~decisions) == measured.flags &&
           r.tilt_lag_rad == measured.tilt_lag_rad &&
           r.tilt_spread_rad == measured.tilt_spread_rad &&
           r.horizontal_mps == measured.horizontal_mps && r.climb_mps == measured.climb_mps &&
           r.future_axial_mps == measured.future_axial_mps &&
           r.usable_wing_fraction == measured.usable_wing_fraction &&
           r.required_rotor_fraction == measured.required_rotor_fraction &&
           r.rotor_fraction == measured.rotor_fraction &&
           r.combined_fraction == measured.combined_fraction &&
           r.previous_thrust_residual_n == measured.previous_thrust_residual_n &&
           r.previous_pitch_residual_nm == measured.previous_pitch_residual_nm;
}

bool observe_reload(const F11Sense& m, const F11Actuators& previous, const F11Law& lane,
                    const F11ThrustLimits& limits, double bank, bool repeated,
                    OtReloadReport& out) noexcept
{
    OtRotorSupport rotor{};
    if (!rotor_support(m, previous, rotor, limits))
        return false;
    const auto angles = std::minmax_element(std::begin(m.feedback.tilt), std::end(m.feedback.tilt));
    const ReloadSample observation{.rotor = rotor,
                                   .mass_kg = m.mass,
                                   .density_kg_m3 = m.density,
                                   .bank_rad = bank,
                                   .axial_mps = m.speed,
                                   .horizontal_mps = std::hypot(m.nav.v[0], m.nav.v[1]),
                                   .climb_mps = -m.nav.v[2],
                                   .wing_fraction = m.wing_fraction,
                                   .min_tilt_rad = *angles.first,
                                   .max_tilt_rad = *angles.second,
                                   .previous_tilt_rad = previous.tilt[0],
                                   .thrust_residual_n = lane.residual[0],
                                   .pitch_residual_nm = lane.residual[2],
                                   .repeated = repeated};
    return assess_reload(observation, out);
}

bool observe_reload(const OtWingInput& x, OtReloadReport& out) noexcept
{
    const ReloadSample observation{.rotor = x.rotor,
                                   .mass_kg = x.mass,
                                   .density_kg_m3 = x.density,
                                   .bank_rad = x.bank,
                                   .axial_mps = x.airspeed,
                                   .horizontal_mps = std::hypot(x.track.vn, x.track.ve),
                                   .climb_mps = x.climb,
                                   .wing_fraction = x.support,
                                   .min_tilt_rad = x.tilt_min,
                                   .max_tilt_rad = x.tilt_max,
                                   .previous_tilt_rad = x.tilt_command,
                                   .thrust_residual_n = x.thrust_deficit,
                                   .pitch_residual_nm = x.pitch_deficit,
                                   .repeated = x.request.repeated_feedback != 0u};
    return assess_reload(observation, out);
}
} // namespace opentriplex
