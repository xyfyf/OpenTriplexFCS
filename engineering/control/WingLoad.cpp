// SPDX-License-Identifier: GPL-3.0-or-later
// 机翼升力分配 / One aerodynamic limit for climb and bank.
// All loads below are accelerations. A rotor may carry part of the
// aircraft in transition, but that never counts as additional wing lift.
#include "wing_internal.h"
#include "SlipControl.hpp"
#include "CorridorProtection.hpp"
#include "WindResponse.hpp"

namespace wing
{
namespace
{
constexpr double forecast_seconds = .75;

double axial_projection(const OtWingInput& x)
{
    // Only a bounded conversion is meaningful at high incidence and in
    // rotor flight. The transfer scheduler checks incidence separately.
    return fmax(.70, cos(x.alpha) * cos(x.beta));
}

double scheduled_normal_acceleration(const OtWingInput& x, const OtTrack& track)
{
    const double v = x.track.ground_speed;
    const double acceleration = v * v * track.turn_curvature;
    return clamp(acceleration, -x.track.lateral_budget, x.track.lateral_budget);
}
// Roll derivative of atan2(V^2 kappa, vertical acceleration). This is
// the planned curvature component only. Cross-track correction, side force
// and changes of climb demand remain closed-loop terms.
double planned_roll_rate(const OtWingInput& x, const OtWingCommand& y)
{
    const auto& track = y.track;
    if (x.request.turn.half_width_m == 0. || track.along <= 0. || y.lateral_blend == 0. ||
        y.lateral_limit == 0. ||
        (y.flags & (OT_BANK_LIMIT | OT_WIND_LIMIT | OT_OUTSIDE_PATH | OT_HIGH_ALPHA |
                    OT_RETURN_LATCH | OT_LIFT_FORECAST | OT_ALLOCATION_LIMIT | OT_ROTOR_SHORTFALL |
                    OT_FLOW_CAUTION | OT_FLOW_LIMIT | OT_CORRIDOR_HELD)))
        return 0.;

    const double speed = x.track.ground_speed;
    const double acceleration = speed * speed * track.turn_curvature;
    const double vertical = y.load.vertical_mps2;
    const double derivative = 2. * speed * x.accel_sp * track.turn_curvature +
                              speed * speed * track.along * track.turn_gradient;
    const double rate = vertical * derivative / (vertical * vertical + acceleration * acceleration);
    return y.lateral_blend * track.capture_weight * clamp(rate, -.12, .12);
}
} // namespace

void measure_airspeed(OtWing& s, const OtWingInput& x, OtWingCommand& y, bool fresh)
{
    // Use the same filtered true airspeed for energy feedback and
    // handover. A gap starts a new derivative history.
    const double v = x.airspeed / axial_projection(x);
    const double previous = s.tas;
    s.tas = fresh ? v : mix(previous, v, dt / (.10 + dt));
    const double slope = clamp((s.tas - previous) / dt, -8., 8.);
    s.accel = fresh ? 0. : mix(s.accel, slope, dt / (.25 + dt));
    y.tas = s.tas;
}

void predict_lift(const OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    const double pressure_factor = .5 * x.density * area * cl_limit / x.mass;
    const double bank_cos = cos(x.bank);
    const double projection = axial_projection(x);
    const double axial_min = sqrt(g / (pressure_factor * bank_cos));
    y.min_tas = axial_min / projection;
    y.reserve = x.airspeed * x.airspeed * pressure_factor * bank_cos / g;

    // 只计减速风险，不预支尚未取得的动压。
    // A positive trend cannot buy lift before it has been observed.
    auto& load = y.load;
    // 空速滤波和顺风变化可能看见同一损失。只取最不利的一项。
    // The pitot trend may already include all of this wind change.
    auto& wind = y.wind_response;
    wind.tas_axial_rate_mps2 = s.accel * projection;
    wind.forecast_rate_mps2 = fmin(0., fmin(wind.tas_axial_rate_mps2, wind.axial_rate_mps2));
    const double decay = wind.forecast_rate_mps2 * forecast_seconds;
    const double axial = fmax(0., x.airspeed + decay);
    load.forecast_axial_mps = axial;
    load.forecast_reserve = axial * axial * pressure_factor * bank_cos / g;
    load.available_mps2 = axial * axial * pressure_factor / lift_margin;
    load.climb_limit_mps2 =
        clamp(load.available_mps2 * bank_cos - g, 0., 2.) * y.flow.climb_fraction;
    if (x.request.envelope.active)
        load.climb_limit_mps2 = fmin(load.climb_limit_mps2,
                                    g * (x.request.envelope.positive_load_g - 1.));
    load.requested_turn_mps2 = scheduled_normal_acceleration(x, y.track);

    // Crossing the protected boundary while still above it blocks
    // acquisition. Actual low lift has its own flag and recovery logic.
    if (y.reserve >= lift_margin && load.forecast_reserve < lift_margin)
        y.flags |= OT_LIFT_FORECAST;
    if (fabs(x.thrust_deficit) > 150. || fabs(x.pitch_deficit) > 150.)
        y.flags |= OT_ALLOCATION_LIMIT;
}

void airspeed_reference(const OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    auto& load = y.load;
    const double upward = g + fmax(0., x.climb_accel_sp);
    // Allow for either a bank already present or the upcoming turn,
    // without applying the same bank factor twice.
    const double requested_load = hypot(upward, load.requested_turn_mps2);
    const double relative = fmax(upward, requested_load * cos(x.bank)) / g;
    y.wind_response.gust_reserve_mps = gust_reserve(y);
    const double extra = s.protection & OT_OVERSPEED ? 0. : y.wind_response.gust_reserve_mps;
    const double protected_min = speed_margin * y.min_tas * sqrt(relative) + extra;
    load.tas_floor_mps = s.returning ? 0. : fmin(max_tas_target - 1., protected_min);

    const double vertical = x.climb_sp + x.wind_down;
    const double air_goal = hypot(y.track.speed_air, vertical);
    y.tas_sp = clamp(air_goal, load.tas_floor_mps, max_tas_target);
    if (!s.returning && air_goal < protected_min)
        y.flags |= OT_LOW_SPEED;
    if (air_goal > max_tas_target)
        y.flags |= OT_OVERSPEED;

    // 恒定风场下对空速平方求导。转向顺风时，保持相同地速所需的空速降低。
    // Differentiate |ground velocity - wind|^2 / 2. The lateral term
    // uses planned curvature, so a large cross-track correction cannot
    // masquerade as a sustained turn in the energy feed-forward.
    const double c = cos(y.track.bearing), sn = sin(y.track.bearing);
    const double along = x.track.wind_n * c + x.track.wind_e * sn;
    const double cross = x.track.wind_e * c - x.track.wind_n * sn;
    const double kinetic_rate = (x.track.ground_speed - along) * x.accel_sp -
                                cross * load.requested_turn_mps2 + vertical * x.climb_accel_sp;
    const double rate = clamp(kinetic_rate / fmax(10., air_goal), -3., 3.);
    // Do not continue driving through an active speed limit.
    load.tas_rate_feed_mps2 =
        (rate < 0. && air_goal <= load.tas_floor_mps) || (rate > 0. && air_goal >= max_tas_target)
            ? 0.
            : rate;
}

double lift_limited_turn(const OtWingLoad& load, double budget, double bank_fraction,
                         double positive_load_g) noexcept
{
    // A bank and a climb spend the same normal-load budget.
    const double maximum = positive_load_g > 0. ? fmin(load.available_mps2, g * positive_load_g)
                                                : load.available_mps2;
    const double square = (maximum - load.vertical_mps2) * (maximum + load.vertical_mps2);
    const double bank_limit = load.vertical_mps2 * tan(.24);
    const double available = fmin(bank_limit, sqrt(fmax(0., square)));
    return fmin(budget, available) * bank_fraction;
}

bool reserve_turn_authority(OtWing& s, const OtWingInput& x, OtWingCommand& y)
{
    // Reserve climb first. A descent must never increase the available
    // turning budget. Keep the rotor contribution outside this calculation.
    auto& load = y.load;
    load.vertical_mps2 = g + fmax(0., y.vertical_accel);
    y.lateral_limit = lift_limited_turn(load, x.track.lateral_budget, y.flow.bank_fraction,
                                        x.request.envelope.positive_load_g);
    if (y.lateral_blend > 0. && fabs(y.track.lateral) > y.lateral_limit) {
        y.track.lateral = copysign(y.lateral_limit, y.track.lateral);
        y.flags |= OT_BANK_LIMIT;
        y.track.flags |= OT_BANK_LIMIT;
    }
    // Use the remaining roll budget, not the larger nominal track limit.
    if (!protect_corridor(s.corridor, x, y))
        return false;
    y.track.bank = atan2(y.track.lateral, load.vertical_mps2);
    // Rebuild the wind triangle after both lateral constraints. The
    // longitudinal term is only predictive while the requested crab is
    // feasible. Sideslip damping retains its own independent small limit.
    if (!update_wind_heading(s.wind_correction_rad_s, x, y) || !update_slip_control(s, x, y))
        return false;
    y.roll_rate_ff = planned_roll_rate(x, y);
    return true;
}

bool load_consistent(const OtWingCommand& y)
{
    const auto& m = y.load;
    return valid_wind_response(y.wind_response, y.track.yaw_rate) &&
           ok(m.forecast_axial_mps, 0., 100.) && ok(m.forecast_reserve, 0., y.reserve) &&
           ok(m.available_mps2, 0., 80.) && ok(m.climb_limit_mps2, 0., 2.) &&
           ok(m.vertical_mps2, g, g + 2.) && bounded(m.requested_turn_mps2, 5.) &&
           ok(m.tas_floor_mps, 0., max_tas_target - 1.) && bounded(m.tas_rate_feed_mps2, 3.) &&
           ok(y.lateral_limit, 0., fmin(5., m.vertical_mps2 * tan(.24))) &&
           bounded(y.roll_rate_ff, .12 * y.lateral_blend) &&
           (y.blend == 0. || y.vertical_accel <= m.climb_limit_mps2) &&
           (y.lateral_blend == 0. || fabs(y.track.lateral) <= y.lateral_limit);
}
} // namespace wing
