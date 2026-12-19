// SPDX-License-Identifier: GPL-3.0-or-later
// 取弧上连续极值，再联立空速、转弯载荷与滚转限制。
#include "TurnWind.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace opentriplex
{
namespace
{
constexpr double pi = std::numbers::pi;
constexpr double g = 9.80665;
constexpr double tolerance = 1.e-11;

bool between(double value, double low, double high)
{
    return value >= low && value <= high;
}

bool valid_turn(const TurnWindRequest& x)
{
    return between(std::abs(x.radius_m), 50., 50000.) && between(x.sweep_rad, 0., 2. * pi) &&
           between(x.preview_half_width_m, 1., 50000.) && between(x.actual_bank_rad, -pi, pi) &&
           between(x.max_lateral_mps2, 0., 1.25) && between(x.max_bank_rad, 0., .24) &&
           between(x.max_roll_rate_rad_s, 0., .12);
}

struct Projection {
    double bearing, along, cross;
};

struct Extremes {
    Projection tail, head, drift;
    double sin_crab, cos_crab;
    double support(Projection p) const
    {
        // |cross| <= (V - along) tan(delta). Keep the sine-scaled
        // inequality until a feasible upper bound makes division safe.
        return p.along * sin_crab + std::abs(p.cross) * cos_crab;
    }

    void include(Projection p)
    {
        if (p.along > tail.along)
            tail = p;
        if (p.along < head.along)
            head = p;
        if (support(p) > support(drift))
            drift = p;
    }
};

Extremes arc_extremes(const TurnWindRequest& x, const WindSolution& entry)
{
    const auto& w = x.wind;
    const Projection start{w.bearing_rad, entry.along_mps, entry.cross_mps};
    Extremes arc{start, start, start, std::sin(w.max_crab_rad), std::cos(w.max_crab_rad)};
    const double strength = std::hypot(w.wind_north_mps, w.wind_east_mps);
    if (x.sweep_rad == 0. || strength == 0.)
        return arc;

    const double hand = x.radius_m > 0. ? 1. : -1.;
    const double exit = std::remainder(w.bearing_rad + hand * x.sweep_rad, 2. * pi);
    const double c = std::cos(exit), s = std::sin(exit);
    arc.include({exit, w.wind_north_mps * c + w.wind_east_mps * s,
                 w.wind_east_mps * c - w.wind_north_mps * s});

    // 沿实际转向检查极值点。跨越正负 pi 时仍保留原弧长。
    // Each projection is sinusoidal. A closed arc only needs its two
    // endpoints plus stationary maxima of along, -along, and each of
    // the two signed crab inequalities. No heading grid is involved.
    const auto include_if_on_arc = [&](double angle, double along, double cross) {
        double distance = hand * std::remainder(angle - w.bearing_rad, 2. * pi);
        if (distance < 0.)
            distance += 2. * pi;
        if (distance <= x.sweep_rad)
            arc.include({std::remainder(angle, 2. * pi), along, cross});
    };
    const double wind = std::atan2(w.wind_east_mps, w.wind_north_mps);
    const double offset = .5 * pi - w.max_crab_rad;
    include_if_on_arc(wind, strength, 0.);
    include_if_on_arc(wind + pi, -strength, 0.);
    include_if_on_arc(wind - offset, strength * arc.sin_crab, strength * arc.cos_crab);
    include_if_on_arc(wind + offset, strength * arc.sin_crab, -strength * arc.cos_crab);
    return arc;
}

struct Envelope {
    double radius, actual_load, roll_denominator;
    double transverse_tail, transverse_head;

    double load(double speed) const
    {
        // Count the worse of the measured bank and the planned turn once.
        return std::max(actual_load, std::hypot(1., speed * speed / (g * radius)));
    }
    double roll_bound(double speed) const
    {
        // For an isolated raised-cosine turn |d(kappa)/ds| <= 1/(R H).
        // d atan(V^2 kappa/g)/dt is bounded by V^3/(g R H), including
        // the roll-out when only the exit tangent remains.
        return speed * speed * speed / roll_denominator;
    }
};

void describe(double speed, const WindRequest& w, const Extremes& arc, const Envelope& e,
              TurnWindSolution& y)
{
    // TAS^2 = V^2 - 2 V along + |wind_horizontal|^2 + vertical^2.
    // The strongest tailwind fixes the lower TAS for any V >= 0.
    y.min_tas_mps = std::hypot(speed - arc.tail.along, e.transverse_tail);
    y.max_tas_mps = std::hypot(speed - arc.head.along, e.transverse_head);
    y.load_factor = e.load(speed);
    y.floor_tas_mps = w.min_tas_mps * std::sqrt(y.load_factor);
    y.lateral_mps2 = speed * speed / e.radius;
    y.bank_rad = std::atan2(y.lateral_mps2, g);
    y.roll_rate_bound_rad_s = e.roll_bound(speed);
}

void check_request(const TurnWindRequest& x, const Extremes& arc, const Envelope& e,
                   TurnWindSolution& y)
{
    const auto& w = x.wind;
    const double speed = w.ground_mps;
    TurnWindSolution actual{};
    describe(speed, w, arc, e, actual);
    const auto check = [&](bool violation, auto flag) {
        if (violation)
            y.flags |= static_cast<unsigned>(flag);
    };
    check(speed < w.min_ground_mps, WindLimit::LowGround);
    check(speed > w.max_ground_mps, WindLimit::HighGround);
    check(speed + tolerance < arc.tail.along + w.min_forward_mps, WindLimit::Forward);
    check(arc.drift.cross != 0. && arc.support(arc.drift) > (speed + tolerance) * arc.sin_crab,
          WindLimit::Drift);
    const bool low = actual.min_tas_mps + tolerance < actual.floor_tas_mps;
    check(low, WindLimit::LowAirspeed);
    check(low && actual.min_tas_mps + tolerance >= w.min_tas_mps, TurnWindLimit::TurnLoad);
    check(actual.max_tas_mps > w.max_tas_mps + tolerance, WindLimit::HighAirspeed);
    // Relative roundoff keeps a zero capability a strict zero.
    constexpr double rounding = 1. + 1.e-14;
    check(actual.lateral_mps2 > x.max_lateral_mps2 * rounding, TurnWindLimit::Lateral);
    check(actual.bank_rad > x.max_bank_rad * rounding, TurnWindLimit::Bank);
    check(actual.roll_rate_bound_rad_s > x.max_roll_rate_rad_s * rounding, TurnWindLimit::RollRate);
}

TurnWindSolution blocked(TurnWindSolution result)
{
    result.status = WindStatus::Unreachable;
    result.flags |= static_cast<unsigned>(WindLimit::NoSpeedInterval);
    return result;
}

bool lift_floor(const WindRequest& w, const Extremes& arc, const Envelope& e, double& low,
                double high)
{
    // Let U = V - along, A = TAS^2, alpha = a^2/(g^2+a^2), a = V^2/R.
    // A/load increases if U > alpha*A/V. The forward and crab bounds
    // imply A/U <= (80+43)/cos(.34)^2 + 34^2/5 < 370 m/s. Also
    // alpha/V <= 1.25^(3/2)/(g^2 sqrt(50)) < .00206 s/m. Thus the
    // loaded floor has at most one crossing, including the bank switch.
    const double transverse2 = e.transverse_tail * e.transverse_tail;
    const double floor2 = w.min_tas_mps * w.min_tas_mps;
    const auto sufficient = [&](double speed) {
        const double forward = speed - arc.tail.along;
        return forward * forward + transverse2 >= floor2 * e.load(speed);
    };
    if (sufficient(low))
        return true;
    if (!sufficient(high)) {
        const double available = std::hypot(high - arc.tail.along, e.transverse_tail);
        if (available + tolerance < w.min_tas_mps * std::sqrt(e.load(high)))
            return false;
        low = high; // Analytically coincident limits, rounded in opposite directions.
        return true;
    }
    // Keep the feasible side. 48 halvings resolve an 80 m/s range
    // to under 3e-13 m/s without a convergence-dependent loop.
    for (unsigned i = 0; i < 48u; ++i) {
        const double mid = .5 * (low + high);
        if (sufficient(mid))
            high = mid;
        else
            low = mid;
    }
    low = high;
    return true;
}
} // namespace

TurnWindSolution solve_turn_wind(const TurnWindRequest& x) noexcept
{
    const auto& w = x.wind;
    const auto entry = solve_wind_triangle(w);
    if (entry.status == WindStatus::Invalid || !valid_turn(x))
        return {};
    const auto arc = arc_extremes(x, entry);
    const double radius = std::abs(x.radius_m);
    const double vertical = w.wind_down_mps + w.climb_mps;
    const Envelope envelope{radius, 1. / std::max(.75, std::cos(x.actual_bank_rad)),
                            g * radius * x.preview_half_width_m,
                            std::hypot(arc.tail.cross, vertical),
                            std::hypot(arc.head.cross, vertical)};
    TurnWindSolution y{.min_tas_bearing_rad = arc.tail.bearing,
                       .max_tas_bearing_rad = arc.head.bearing,
                       .crab_limit_bearing_rad = arc.drift.bearing};
    check_request(x, arc, envelope, y);
    if (!entry.feasible() || envelope.transverse_head >= w.max_tas_mps)
        return blocked(y);
    // Zero crab can hold a single aligned tangent. Any non-zero arc
    // under non-zero horizontal wind contains a non-aligned tangent.
    if ((arc.sin_crab == 0. && x.sweep_rad > 0. &&
         (w.wind_north_mps != 0. || w.wind_east_mps != 0.)) ||
        (arc.drift.cross != 0. &&
         arc.support(arc.drift) > (w.max_ground_mps + tolerance) * arc.sin_crab)) {
        y.flags |= static_cast<unsigned>(WindLimit::Drift);
        return blocked(y);
    }

    double low = std::max(w.min_ground_mps, arc.tail.along + w.min_forward_mps);
    if (arc.sin_crab > 0.)
        low = std::max(low, arc.support(arc.drift) / arc.sin_crab);
    const double side = envelope.transverse_head;
    const double tas_cap =
        arc.head.along + std::sqrt((w.max_tas_mps - side) * (w.max_tas_mps + side));
    double high = std::min({w.max_ground_mps, tas_cap, std::sqrt(x.max_lateral_mps2 * radius),
                            std::sqrt(g * std::tan(x.max_bank_rad) * radius),
                            std::cbrt(x.max_roll_rate_rad_s * envelope.roll_denominator)});
    if (low > high + tolerance)
        return blocked(y);
    if (low > high)
        low = high = std::clamp(.5 * (low + high), w.min_ground_mps, w.max_ground_mps);
    if (!lift_floor(w, arc, envelope, low, high))
        return blocked(y);

    // Do not turn a speed already on an analytic boundary into a step.
    if (!y.flags) {
        low = std::min(low, w.ground_mps);
        high = std::max(high, w.ground_mps);
    }
    y.min_ground_mps = low;
    y.max_ground_mps = high;
    y.ground_mps = std::clamp(w.ground_mps, low, high);
    describe(y.ground_mps, w, arc, envelope, y);
    y.lateral_mps2 = std::copysign(y.lateral_mps2, x.radius_m);
    y.bank_rad = std::copysign(y.bank_rad, x.radius_m);
    y.status = y.flags ? WindStatus::Adjusted : WindStatus::Exact;
    return y;
}
} // namespace opentriplex
