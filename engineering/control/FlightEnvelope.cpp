// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightEnvelope.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool between(double x, double lo, double hi) noexcept
{
    return lo <= x && x <= hi;
}

LaneEnvelope measure(const EnvelopeProfile& profile, const LaneSample& sample) noexcept
{
    LaneEnvelope r{};
    const auto& force = sample.navigation.specific_force_mps2;
    const auto& temperature = sample.hottest_winding_c;
    const auto& air = sample.air;
    if (!force || !std::isfinite(force->down) || !sample.measured.within_limits() ||
        !between(air.density_kg_m3, .7, 1.5) || !between(air.axial_speed_mps, 0., 100.) ||
        (!temperature && profile.require_temperature) ||
        (temperature && !between(*temperature, -80., 300.)))
        return {.reasons = MissingObservation};
    r.hottest_winding_c = temperature;
    if (temperature && *temperature >= profile.trip_c)
        r.reasons |= ThermalTrip;
    else if (temperature && *temperature >= profile.warn_c)
        r.reasons |= ThermalCaution;

    // Body z points down. The accelerometer already reports specific force.
    r.normal_g = -force->down / F11_G;
    const double speed = air.axial_speed_mps * std::sqrt(air.density_kg_m3 / 1.225);
    r.equivalent_axial_mps = speed;
    if (speed > profile.speed.back().equivalent_axial_mps) {
        r.reasons |= OutsideSpeed;
        return r;
    }
    const auto high = std::lower_bound(profile.speed.begin() + 1, profile.speed.end(), speed,
        [](const auto& point, double v) { return point.equivalent_axial_mps < v; });
    const auto& a = *(high - 1);
    const auto& b = *high;
    const double t = (speed - a.equivalent_axial_mps) /
                     (b.equivalent_axial_mps - a.equivalent_axial_mps);
    r.min_tilt_rad = std::lerp(a.min_tilt_rad, b.min_tilt_rad, t);
    r.max_tilt_rad = std::lerp(a.max_tilt_rad, b.max_tilt_rad, t);
    r.max_load_g = std::lerp(a.max_load_g, b.max_load_g, t);
    r.lower_margin_g = r.normal_g - std::lerp(a.min_load_g, b.min_load_g, t);
    r.upper_margin_g = r.max_load_g - r.normal_g;
    const double margin = std::min(r.lower_margin_g, r.upper_margin_g);
    if (margin < 0.)
        r.reasons |= OutsideLoad;
    else if (margin <= profile.load_buffer_g)
        r.reasons |= LoadCaution;
    for (double tilt : sample.measured.tilt_radians)
        if (!between(tilt, r.min_tilt_rad, r.max_tilt_rad))
            r.reasons |= OutsideTilt;
    return r;
}
} // namespace

bool EnvelopeProfile::valid() const noexcept
{
    if (speed.front().equivalent_axial_mps != 0. || !between(load_buffer_g, .01, .5) ||
        !between(warn_c, -40., 199.) || !between(trip_c, warn_c + 1., 200.) ||
        !(loading[0].mass_kg < loading[1].mass_kg))
        return false;
    for (const auto& x : loading)
        if (!between(x.mass_kg, 1600., 3000.) || !between(x.aft_m, -.35, x.forward_m) ||
            !between(x.forward_m, x.aft_m, .35) || !between(x.lateral_m, 0., .35) ||
            !between(x.vertical_m, 0., .35))
            return false;
    double last = -1.;
    for (const auto& x : speed) {
        if (!between(x.equivalent_axial_mps, last + .01, 100.) ||
            !between(x.min_tilt_rad, 0., x.max_tilt_rad) ||
            !between(x.max_tilt_rad, x.min_tilt_rad, F11_HALF_PI) ||
            !between(x.min_load_g, -3., 1. - load_buffer_g) ||
            !between(x.max_load_g, 1. + load_buffer_g, 4.))
            return false;
        last = x.equivalent_axial_mps;
    }
    return true;
}

bool EnvelopeProfile::admits(const Aircraft& aircraft) const noexcept
{
    const auto& a = loading[0];
    const auto& b = loading[1];
    if (!valid() || !between(aircraft.mass_kg, a.mass_kg, b.mass_kg))
        return false;
    const double t = (aircraft.mass_kg - a.mass_kg) / (b.mass_kg - a.mass_kg);
    const auto& cg = aircraft.center_of_gravity_m;
    return between(cg.forward, std::lerp(a.aft_m, b.aft_m, t),
                   std::lerp(a.forward_m, b.forward_m, t)) &&
           std::abs(cg.right) <= std::lerp(a.lateral_m, b.lateral_m, t) &&
           std::abs(cg.down) <= std::lerp(a.vertical_m, b.vertical_m, t);
}

bool EnvelopeReport::allowed() const noexcept
{
    return lanes <= 7u && (lanes & (lanes - 1u)) &&
           !(reasons & ~unsigned(LoadCaution | ThermalCaution | PowerConstrained | AwaitingClearance));
}

bool EnvelopeReport::hold() const noexcept
{
    return (reasons & (LoadCaution | ThermalCaution | AwaitingClearance)) != 0u;
}

OtEnvelopeLimits EnvelopeReport::limits() const noexcept
{
    return allowed() ? OtEnvelopeLimits{1u, unsigned(hold()), max_tilt_rad, positive_load_g}
                     : OtEnvelopeLimits{};
}

EnvelopeReport assess_envelope(const EnvelopeProfile& profile, const Aircraft& aircraft,
                               const SensorFrame& frame, unsigned lanes,
                               const Actuators& previous) noexcept
{
    if (!profile.valid())
        return {.reasons = InvalidProfile};
    if (!profile.admits(aircraft))
        return {.reasons = OutsideLoading};
    if (lanes > 7u || !(lanes & (lanes - 1u)) || !previous.valid_command() ||
        (frame.thrust_limits && !frame.thrust_limits->reachable_from(previous)))
        return {.reasons = MissingObservation};
    EnvelopeReport r{.lanes = lanes, .max_tilt_rad = F11_HALF_PI, .positive_load_g = 4.};
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!(lanes & (1u << i)))
            continue;
        auto& local = r.lane[i];
        const auto& sample = frame.lanes[i];
        local = measure(profile, sample);
        if (!sample.qualified || sample.frame != frame.number)
            local.reasons |= MissingObservation;
        r.reasons |= local.reasons;
        if (local.reasons)
            r.limiting_lanes |= 1u << i;
        r.min_tilt_rad = std::max(r.min_tilt_rad, local.min_tilt_rad);
        r.max_tilt_rad = std::min(r.max_tilt_rad, local.max_tilt_rad);
        r.positive_load_g = std::min(r.positive_load_g,
                                     std::max(1., local.max_load_g - profile.load_buffer_g));
    }
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double free = std::min(7000., previous.thrust_newtons[i] + F11_THRUST_STEP_N);
        const double upper = frame.thrust_limits ? std::min(free, frame.thrust_limits->upper_n[i]) : free;
        if (upper < free)
            r.constrained_stations |= 1u << i;
        r.thrust_available_n += upper;
    }
    if (r.constrained_stations)
        r.reasons |= PowerConstrained;
    if (r.hold()) {
        r.max_tilt_rad = std::min(r.max_tilt_rad, previous.tilt_radians[0]);
        r.positive_load_g = 1.;
    }
    if (r.min_tilt_rad > r.max_tilt_rad)
        r.reasons |= NoIntersection;
    return r;
}
} // namespace opentriplex
