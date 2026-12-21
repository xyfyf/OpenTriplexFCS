// SPDX-License-Identifier: GPL-3.0-or-later
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "WindReview.hpp"
#include "WindResponse.hpp"
#include "WindKinematics.hpp"
#include "tilt_internal.h"
#include "wing_internal.h"
#include <cmath>

namespace wing
{
namespace
{
bool timed(const OtWindStamp& stamp, const OtWindTrend& trend) noexcept
{
    if (!stamp.valid)
        return !stamp.time_us && !stamp.release_us && !trend.flags;
    return stamp.valid == 1u && trend.flags && stamp.release_us - stamp.time_us == trend.age_us;
}

bool forecast_matches(const F11Sense& sample, double bank, const OtWingCommand& y) noexcept
{
    const auto& load = y.load;
    const double pressure = .5 * sample.density * area * cl_limit / sample.mass;
    const double axial = std::fmax(0., sample.speed + .75 * y.wind_response.forecast_rate_mps2);
    const double lift = sample.speed * sample.speed * pressure * std::cos(bank) / g;
    const double future = axial * axial * pressure * std::cos(bank) / g;
    const bool losing = lift >= lift_margin && future < lift_margin;
    return load.forecast_axial_mps == axial && load.forecast_reserve == future &&
           y.reserve == lift && load.available_mps2 == axial * axial * pressure / lift_margin &&
           losing == bool(y.flags & OT_LIFT_FORECAST);
}

// Rebuild the direction of relative motion from the original lane.
// Do not use a reported angle of attack to reconstruct its own validity.
OtWingInput observation(const F11Sense& m) noexcept
{
    double attitude[3]{}, relative[3]{}, air[3]{};
    euler11(m.nav.q, attitude);
    for (unsigned i = 0; i < 3u; ++i)
        relative[i] = m.nav.v[i] - m.wind[i];
    rotate11(m.nav.q, relative, true, air);
    OtWingInput x{};
    x.track = {.vn = m.nav.v[0], .ve = m.nav.v[1], .wind_n = m.wind[0], .wind_e = m.wind[1]};
    x.airspeed = m.speed;
    x.density = m.density;
    x.mass = m.mass;
    x.alpha = rm11_atan2(air[2], std::fmax(1., air[0]));
    x.beta = rm11_atan2(air[1], std::fmax(1., rm11_hypot(air[0], air[2])));
    x.bank = attitude[0];
    x.pitch = attitude[1];
    x.heading_rad = attitude[2];
    x.degraded = m.retain || m.synchronize || m.inhibit_unloading || m.unavailable || m.jammed ||
                 m.locked_surface || m.supply_lost;
    x.gyro_valid = !m.fixed_heading;
    x.wind_down = m.wind[2];
    x.wind_stamp = m.wind_stamp;
    return x;
}
} // namespace

bool matches_wind_observation(const F11Sense& m, const F11Flight& flight,
                              const OtWingCommand& y) noexcept
{
    const auto& r = y.wind_response;
    if (!timed(m.wind_stamp, r.trend) || !valid_wind_response(r, y.track.yaw_rate) ||
        flight.request.heading_selected > 1u || !ok(flight.request.heading_limit, 0., pi) ||
        (m.wind_stamp.valid && (y.flags & OT_FRAME_GAP) && !(r.trend.flags & OT_WIND_TREND_RESET)))
        return false;
    auto x = observation(m);
    if (!forecast_matches(m, x.bank, y) || r.gust_reserve_mps != gust_reserve(y))
        return false;
    if (!(r.trend.flags & OT_WIND_TREND_ACTIVE))
        return true;
    const auto& rate = r.trend.rate_mps2;
    const auto axial =
        opentriplex::axial_wind_rate({rate[0], rate[1], rate[2]}, x.pitch, x.heading_rad);
    if (!axial || *axial != r.axial_rate_mps2)
        return false;
    if (r.correction_rad_s == 0.)
        return true;
    x.request = flight.request;
    // Recompute signed travel. An out-of-date positive along-track
    // readout must not qualify a stationary or reversing aircraft.
    const double along =
        x.track.vn * std::cos(y.track.course) + x.track.ve * std::sin(y.track.course);
    return y.track.along == along && wind_steering_permitted(x, y);
}

bool rebuild_wind(const F11Sense& m, const OtWing& before, uint32_t frame, const F11WindWitness& w,
                  bool heading_selected, OtWingCommand& y, OtEnvelopeLimits limits) noexcept
{
    if (w.valid != 1u || w.mode >= OT_FALLBACK || !bounded(w.longitudinal_mps2, 3.) ||
        !bounded(w.lateral_mps2, 1.4) || !bounded(w.course_rad, pi) || !ok(w.blend, 0., 1.) ||
        !ok(w.heading_blend, 0., w.blend) || !ok(w.lateral_blend, 0., w.blend) ||
        !bounded(w.vertical_mps2, 2.) || !ok(m.mass, 1600., 3000.) || !ok(m.density, .7, 1.5) ||
        !ok(m.speed, 0., 100.))
        return false;
    OtWingInput x = observation(m);
    x.request.heading_selected = heading_selected;
    x.request.envelope = limits;
    x.accel_sp = w.longitudinal_mps2;
    x.track.lateral_budget = 1.4;
    const uint32_t elapsed = frame - before.frame;
    if (before.started && (!elapsed || elapsed >= UINT32_C(0x80000000)))
        return false;
    const bool gap = before.started && elapsed != 1u;
    if (gap != bool(w.flags & OT_FRAME_GAP) || x.degraded)
        return false;

    // Use this lane's own pressure trend, wind samples and flow history.
    OtWing state = before;
    y = {};
    if (!observe_wind(state.wind_history, x, gap, y.wind_response))
        return false;
    measure_airspeed(state, x, y, !before.started || gap);
    protect_flow(state, x, y, !before.started || gap);
    predict_lift(state, x, y);
    constexpr unsigned checked = OT_LIFT_FORECAST | OT_FLOW_CAUTION | OT_FLOW_LIMIT;
    if ((w.flags ^ y.flags) & checked)
        return false;
    y.flags = w.flags;
    y.mode = w.mode;
    y.blend = w.blend;
    y.wind_response.gust_reserve_mps = gust_reserve(y);
    y.lateral_blend = w.lateral_blend;
    y.heading_blend = w.heading_blend;
    y.corridor.history.held = bool(w.flags & OT_CORRIDOR_HELD);
    y.track.lateral = w.lateral_mps2;
    y.track.course = w.course_rad;
    y.track.along = x.track.vn * std::cos(w.course_rad) + x.track.ve * std::sin(w.course_rad);
    y.vertical_accel = w.vertical_mps2;
    y.load.vertical_mps2 = g + std::fmax(0., w.vertical_mps2);
    y.lateral_limit = lift_limited_turn(y.load, x.track.lateral_budget, y.flow.bank_fraction,
                                        limits.positive_load_g);
    if (y.lateral_limit != w.lateral_limit_mps2 ||
        (w.lateral_blend > 0. && std::abs(w.lateral_mps2) > y.lateral_limit) ||
        (w.blend > 0. && w.vertical_mps2 > y.load.climb_limit_mps2))
        return false;
    return update_wind_heading(state.wind_correction_rad_s, x, y) &&
           y.wind_response.requested_yaw_rad_s == w.requested_yaw_rad_s &&
           y.wind_response.correction_rad_s == w.correction_rad_s;
}
} // namespace wing
#endif
