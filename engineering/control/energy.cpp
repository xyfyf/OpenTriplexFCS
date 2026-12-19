// SPDX-License-Identifier: GPL-3.0-or-later
// Specific total-energy rate sets propulsive force. Balance of potential
// and kinetic energy sets vertical acceleration for the lift/trim solver.
// The solver, actuator geometry and rate loop remain shared in conversion.
#include "wing_internal.h"
#include "EnergyProtection.hpp"
#include "ClimbPower.hpp"

namespace wing
{
namespace
{
constexpr double speed_max = max_tas_target + 1.;
void protect(OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    // An active flow limit can block the first transfer increment.
    // Still check for conflicting overspeed and incidence protection.
    if ((s.blend <= 0. && !(s.mode == OT_TRANSFER && y.flow.limiting)) || s.mode == OT_FALLBACK) {
        s.recovery = s.protection = 0;
        return;
    }
    unsigned alarms = 0;
    if (y.reserve < 1.065)
        alarms |= OT_LOW_SPEED;
    if (x.alpha > .218 || (y.flow.limiting & OT_FLOW_UPPER_ALPHA))
        alarms |= OT_HIGH_ALPHA;
    if (y.tas > speed_max)
        alarms |= OT_OVERSPEED;
    if (x.climb < -2.5 && x.height_sp > x.altitude + 1. && x.thrust_deficit > 150.)
        alarms |= OT_SINK;
    if (alarms) {
        // Never ask simultaneously for overspeed braking and acceleration.
        // A speed conflict keeps the incidence limit and requests reload.
        s.protection = alarms;
        s.recovery = 0;
    } else if (s.protection) {
        const bool good = y.reserve > 1.16 && x.alpha < .2 && y.tas < speed_max - 2. &&
                          x.climb > -2. && x.thrust_deficit < 150.;
        s.recovery = good ? increment(s.recovery, 200u) : 0u;
        if (s.recovery >= 200u)
            s.protection = s.recovery = 0;
    }
    y.flags |= s.protection;
}

// Saturation in one direction may still permit the integral to unwind.
// Crossing zero into the blocked direction is suppressed.
double integrate(double retained, double update, double bound, double allocation, double limiting)
{
    double result = clamp(retained + update, -bound, bound);
    // A current demand limit takes effect even if the last allocation
    // failed in the opposite direction.
    const bool blocked =
        (fabs(allocation) > 150. && allocation * update > 0.) || limiting * update > 0.;
    if (blocked) {
        if (update * retained >= 0.)
            result = retained;
        else if (update * result > 0.)
            result = 0.;
    }
    return result;
}
} // namespace

bool energy(OtWing& s, const OtWingInput& x, OtWingCommand& y, bool fresh, EnergyRetained *retained)
{
    protect(s, x, y);
    y.measured_protection = s.protection;
    const bool slow = (s.protection & (OT_LOW_SPEED | OT_HIGH_ALPHA | OT_SINK)) != 0u;
    const bool fast = (s.protection & OT_OVERSPEED) != 0u;
    if (slow && fast) {
        s.returning = 1;
        s.mode = y.mode = OT_RELOAD;
        y.flags |= OT_RETURN_LATCH;
        y.tilt_ceiling = fmin(y.tilt_ceiling, fmin(1.20, x.tilt_command));
        y.tilt_rate = .30;
    }
    airspeed_reference(s, x, y);
    const double potential = g * clamp(x.height_sp - x.altitude, -12., 12.);
    const double kinetic = .5 * (y.tas_sp * y.tas_sp - y.tas * y.tas);
    y.energy = potential + kinetic;
    y.balance = potential - kinetic;
    const double speed = fmax(20., s.tas);
    const double feed = g * x.climb_sp + y.tas_sp * y.load.tas_rate_feed_mps2;
    y.power_measured = g * x.climb + s.tas * s.accel;
    const double damping = .16 * clamp(feed - y.power_measured, -70., 70.);
    y.power_sp = feed + .72 * y.energy + s.power_i + damping;
    double thrust = y.power_sp / speed;
    if (fast)
        thrust = fmin(thrust, -1.);
    else if (slow)
        thrust = fmax(thrust, 1.6);
    y.thrust_accel = clamp(thrust, -2.1, 2.5);
    if (y.thrust_accel != thrust || fabs(x.thrust_deficit) > 150.)
        y.flags |= OT_POWER_LIMIT;

    // Height priority at trim. As the speed margin collapses, exchange
    // some height for kinetic energy and suppress any positive climb bias.
    const double weight = slow ? .70 : .065;
    const double balance = potential - weight * kinetic;
    y.climb_demand = clamp(x.climb_sp + .66 * balance / g + s.balance_i, -3.5, 3.5);
    if (slow)
        y.climb_demand = fmin(y.climb_demand, 0.);
    if (fast && !slow)
        y.climb_demand = fmax(y.climb_demand, .20);
    // Reserve the kinetic-energy rate before committing positive climb.
    // The independent measured-energy guard can only reduce this request.
    if (x.power_path.status != OT_PATH_POWER_OFF &&
        opentriplex::power_governs_climb(y.mode, y.flags, y.blend, fast)) {
        const auto limit = opentriplex::limit_climb({.path = x.power_path,
                                                     .mass_kg = x.mass,
                                                     .density_kg_m3 = x.density,
                                                     .bank_rad = x.bank,
                                                     .wind_down_mps = x.wind_down,
                                                     .tas_rate_mps2 = y.load.tas_rate_feed_mps2,
                                                     .requested_mps = y.climb_demand});
        if (!limit)
            return false;
        y.climb_power = *limit;
        y.climb_demand = limit->permitted_mps;
        if (limit->flags & (OT_CLIMB_POWER_LIMITED | OT_CLIMB_POWER_UNAVAILABLE |
                            OT_CLIMB_POWER_LOW_LIFT | OT_CLIMB_POWER_BELOW_LEVEL))
            y.flags |= OT_POWER_LIMIT;
        if (limit->flags & OT_CLIMB_POWER_LIMITED)
            y.flags |= OT_CLIMB_LIMIT;
    }
    const bool capped = opentriplex::at_climb_ceiling(y.climb_power, x.climb_accel_sp);
    // Keep the requested power unchanged. Reducing thrust at the same
    // time as climb would defeat the purpose of recovering airspeed.
    const EnergySample observation{
        .enabled = s.mode == OT_WING && s.blend > 0. && !s.returning && !fast,
        .fresh = fresh,
        .thrust_limited = y.thrust_accel >= 2.5 || x.thrust_deficit > 150. ||
                          (y.climb_power.flags & OT_CLIMB_POWER_BELOW_LEVEL) != 0u,
        .tas_mps = y.tas,
        .target_mps = y.tas_sp,
        .tas_rate_mps2 = s.accel,
        .requested_w_kg = y.power_sp,
        .measured_w_kg = y.power_measured,
        .climb_demand_mps = y.climb_demand};
    if (!protect_energy(observation, s.energy_guard, y.energy_guard))
        return false;
    if (s.energy_guard.held)
        y.flags |= OT_ENERGY_DEFICIT;
    y.climb_demand = y.energy_guard.permitted_mps;
    const double climb_feed =
        (s.energy_guard.held || capped) ? fmin(0., x.climb_accel_sp) : x.climb_accel_sp;
    y.climb_feed_mps2 = climb_feed;
    const double az = 2.05 * (y.climb_demand - x.climb) + climb_feed;
    // A climb request may use only the vertical lift left at the current
    // bank angle. Freeze further integration in the saturated direction.
    const double climb_ceiling = s.blend > 0. ? y.load.climb_limit_mps2 : 2.;
    y.vertical_accel = clamp(az, -2., climb_ceiling);
    if (climb_ceiling < 2. && az > climb_ceiling)
        y.flags |= OT_CLIMB_LIMIT;
    y.pitch_upper = .21;
    if (slow) {
        // Lower the pitch ceiling relative to measured incidence. The
        // common pitch slew limit still applies during this protection.
        y.pitch_upper = clamp(x.pitch + .195 - x.alpha, -.10, .21);
    }
    y.pitch_upper = fmin(y.pitch_upper, y.flow.pitch_ceiling_rad);
    if (y.vertical_accel != az || fabs(x.pitch_deficit) > 150. || slow ||
        y.flow.pitch_floor_rad > -.18 || y.flow.pitch_ceiling_rad < .21)
        y.flags |= OT_PITCH_LIMIT;
    if (s.blend <= 0.) {
        s.power_i = s.balance_i = 0.;
        if (retained)
            *retained = {};
    } else {
        const double authority = s.blend * dt;
        const double power_input = slow || fast ? 0. : .09 * clamp(y.energy, -150., 150.);
        const double balance_input = slow || fast ? 0. : .12 * clamp(balance / g, -2., 2.);
        const EnergyRetained start{s.power_i * (1. - dt / 12.), s.balance_i * (1. - dt / 12.)};
        if (retained)
            *retained = start;
        // In vector control the present force and pitch shortfalls are
        // applied after allocation. Keep the local demand limits here.
        s.power_i = integrate(start.power_w_kg, authority * power_input, 30.,
                              retained ? 0. : x.thrust_deficit, thrust - y.thrust_accel);
        // A saturated positive climb must not leave a hidden climb
        // integral waiting for the very first frame of resumed authority.
        const double limit =
            (s.energy_guard.held || capped) && balance_input > 0. ? 1. : az - y.vertical_accel;
        s.balance_i = integrate(start.balance_mps, authority * balance_input, .75,
                                retained ? 0. : x.pitch_deficit, limit);
    }
    const double commanded = clamp(y.track.crab + y.track.intercept, -.50, .50);
    if (fresh || s.blend == 0.)
        s.yaw_offset = commanded;
    else
        s.yaw_offset =
            clamp(s.yaw_offset + clamp(commanded - s.yaw_offset, -.09 * dt, .09 * dt), -.50, .50);
    return true;
}
} // namespace wing
