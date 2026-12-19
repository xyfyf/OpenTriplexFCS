// SPDX-License-Identifier: GPL-3.0-or-later
// Specific total-energy rate sets propulsive force. Balance of potential
// and kinetic energy sets vertical acceleration for the lift/trim solver.
// The solver, actuator geometry and rate loop remain shared in conversion.
#include "wing_internal.h"

namespace wing
{
namespace
{
constexpr double speed_max = 78.;
void protect(OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    if (s.blend <= 0. || s.mode == OT_FALLBACK) {
        s.recovery = s.protection = 0;
        return;
    }
    unsigned alarms = 0;
    if (y.reserve < 1.065)
        alarms |= OT_LOW_SPEED;
    if (x.alpha > .218)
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
double integrate(double value, double update, double bound, double residual)
{
    const double retained = value * (1. - dt / 12.);
    double result = clamp(retained + update, -bound, bound);
    if (residual * update > 0.) {
        if (residual * retained >= 0.)
            result = retained;
        else if (residual * result > 0.)
            result = 0.;
    }
    return result;
}
} // namespace

void energy(OtWing& s, const OtWingInput& x, OtWingCommand& y, bool fresh)
{
    // Dynamic pressure here measures only the axial component. Avoid
    // dividing by a vanishing projection during the rotor-borne phase.
    const double v = x.airspeed / fmax(.70, cos(x.alpha) * cos(x.beta));
    const double previous = s.tas;
    s.tas = fresh ? v : mix(previous, v, dt / (.10 + dt));
    const double derivative = clamp((s.tas - previous) / dt, -8., 8.);
    s.accel = fresh ? 0. : mix(s.accel, derivative, dt / (.25 + dt));
    y.tas = s.tas;
    protect(s, x, y);
    const bool slow = (s.protection & (OT_LOW_SPEED | OT_HIGH_ALPHA | OT_SINK)) != 0u;
    const bool fast = (s.protection & OT_OVERSPEED) != 0u;
    if (slow && fast) {
        s.returning = 1;
        s.mode = y.mode = OT_RELOAD;
        y.flags |= OT_RETURN_LATCH;
        y.tilt_ceiling = fmin(1.20, x.tilt_command);
        y.tilt_rate = .30;
    }
    const double speed_floor = fmin(speed_max - 2., 1.06 * y.min_tas);
    // A commanded descent or deceleration may start a deliberate return.
    // Do not raise the speed setpoint as the rotors are reloaded.
    const double floor = s.returning ? 0. : speed_floor;
    const double air_goal = hypot(y.track.speed_air, x.climb_sp + x.wind_down);
    y.tas_sp = clamp(air_goal, floor, speed_max - 1.);
    if (air_goal < floor)
        y.flags |= OT_LOW_SPEED;
    if (air_goal > speed_max - 1.)
        y.flags |= OT_OVERSPEED;
    const double potential = g * clamp(x.height_sp - x.altitude, -12., 12.);
    const double kinetic = .5 * (y.tas_sp * y.tas_sp - y.tas * y.tas);
    y.energy = potential + kinetic;
    y.balance = potential - kinetic;
    const double speed = fmax(20., s.tas);
    const double vdot_sp = x.accel_sp *
                           (x.track.ground_speed - x.track.wind_n * cos(y.track.bearing) -
                            x.track.wind_e * sin(y.track.bearing)) /
                           fmax(10., air_goal);
    const double feed = g * x.climb_sp + y.tas_sp * clamp(vdot_sp, -3., 3.);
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
    const double az = 2.05 * (y.climb_demand - x.climb) + x.climb_accel_sp;
    y.vertical_accel = clamp(az, -2., 2.);
    y.pitch_upper = .21;
    if (slow) {
        // Lower the pitch ceiling relative to measured incidence. The
        // common pitch slew limit still applies during this protection.
        y.pitch_upper = clamp(x.pitch + .195 - x.alpha, -.10, .21);
    }
    if (y.vertical_accel != az || fabs(x.pitch_deficit) > 150. || slow)
        y.flags |= OT_PITCH_LIMIT;
    if (s.blend <= 0.) {
        s.power_i = s.balance_i = 0.;
    } else {
        const double authority = s.blend * dt;
        const double excess = thrust - y.thrust_accel;
        const double missing = fabs(x.thrust_deficit) > 150. ? x.thrust_deficit : excess;
        const double pitch = fabs(x.pitch_deficit) > 150. ? x.pitch_deficit : az - y.vertical_accel;
        const double power_input = slow || fast ? 0. : .09 * clamp(y.energy, -150., 150.);
        const double balance_input = slow || fast ? 0. : .12 * clamp(balance / g, -2., 2.);
        s.power_i = integrate(s.power_i, authority * power_input, 30., missing);
        s.balance_i = integrate(s.balance_i, authority * balance_input, .75, pitch);
    }
    // Slip damping is bounded independently from course feed-forward.
    // A positive body-y air velocity calls for a positive yaw correction.
    y.rate_ff = clamp(y.track.yaw_rate + clamp(.18 * x.beta, -.025, .025), -.11, .11);
    const double commanded = clamp(y.track.crab + y.track.intercept, -.50, .50);
    if (fresh || s.blend == 0.)
        s.yaw_offset = commanded;
    else
        s.yaw_offset =
            clamp(s.yaw_offset + clamp(commanded - s.yaw_offset, -.09 * dt, .09 * dt), -.50, .50);
}
} // namespace wing
