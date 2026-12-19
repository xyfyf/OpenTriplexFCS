// SPDX-License-Identifier: GPL-3.0-or-later
// 侧滑抑制与航向前馈 / Rebuild the rate using one lane's own measurements.
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "SlipControl.hpp"
#include "wing_internal.h"
#include "tilt_internal.h"
#include <cmath>

namespace wing
{
namespace
{
bool permitted(unsigned flags, bool flow_limited, bool corridor_held) noexcept
{
    // Leave the direction of recovery to the active protection. The
    // coordinated turn is still evaluated at the protected bank demand.
    return !(flags & (OT_NO_AUTHORITY | OT_WIND_LIMIT | OT_OUTSIDE_PATH)) && !flow_limited &&
           !corridor_held;
}

bool same(const OtSlipReport& a, const OtSlipReport& b) noexcept
{
    const auto& x = a.history;
    const auto& y = b.history;
    return x.frame == y.frame && x.started == y.started && x.active == y.active &&
           x.beta_rad == y.beta_rad && x.rate_error_rad_s == y.rate_error_rad_s &&
           x.integral_rad_s == y.integral_rad_s && x.correction_rad_s == y.correction_rad_s &&
           a.flags == b.flags && a.pressure_pa == b.pressure_pa && a.weight == b.weight &&
           a.pitch_rate_rad_s == b.pitch_rate_rad_s &&
           a.coordinated_r_rad_s == b.coordinated_r_rad_s &&
           a.measured_r_rad_s == b.measured_r_rad_s &&
           a.previous_yaw_residual_nm == b.previous_yaw_residual_nm &&
           a.base_rad_s == b.base_rad_s && a.output_rad_s == b.output_rad_s;
}
} // namespace

bool update_slip_control(OtWing& s, const OtWingInput& x, OtWingCommand& y) noexcept
{
    const bool free_heading = x.request.heading_limit == 0. || x.request.heading_limit >= pi;
    const SlipInput sample{.frame = x.request.frame,
                           .beta_rad = x.beta,
                           .bank_rad = x.bank,
                           .pitch_rad = x.pitch,
                           .body_q_rad_s = x.body_q_rad_s,
                           .body_r_rad_s = x.body_r_rad_s,
                           .airspeed_mps = x.airspeed,
                           .density_kg_m3 = x.density,
                           .heading_blend = y.heading_blend,
                           .turn_rate_rad_s = y.track.yaw_rate,
                           .previous_yaw_residual_nm = x.yaw_deficit_nm,
                           .enabled = x.gyro_valid && !x.degraded && free_heading &&
                                      permitted(y.flags, y.flow.limiting, y.corridor.history.held),
                           .frame_gap = bool(y.flags & OT_FRAME_GAP),
                           .repeated_feedback = bool(x.request.repeated_feedback)};
    if (!slip_damper(s.slip, sample, y.slip))
        return false;
    y.rate_ff = y.slip.output_rad_s;
    return true;
}

bool matches_slip_observation(const F11Sense& m, const F11Flight& f,
                              const OtWingCommand& y) noexcept
{
    const auto& report = y.slip;
    if (!valid_slip_report(report) || !report.history.started ||
        report.history.frame != f.request.frame || report.base_rad_s != y.track.yaw_rate ||
        report.output_rad_s != y.rate_ff || report.measured_r_rad_s != m.nav.omega[2] ||
        report.pressure_pa != .5 * m.density * m.speed * m.speed ||
        bool(report.flags & OT_SLIP_GAP) != bool(y.flags & OT_FRAME_GAP) ||
        bool(report.flags & OT_SLIP_REPEAT) != bool(f.request.repeated_feedback))
        return false;
    if (report.history.active &&
        (m.fixed_heading || y.heading_blend == 0. || y.mode == OT_FALLBACK ||
         (f.request.heading_limit > 0. && f.request.heading_limit < pi) ||
         !permitted(y.flags, y.flow.limiting, y.corridor.history.held)))
        return false;
    double attitude[3]{};
    euler11(m.nav.q, attitude);
    const double c = std::cos(attitude[0]), s = std::sin(attitude[0]);
    const double pitch_rate = c * m.nav.omega[1] - s * m.nav.omega[2];
    return report.pitch_rate_rad_s == pitch_rate &&
           report.coordinated_r_rad_s ==
               c * std::cos(attitude[1]) * y.track.yaw_rate - s * pitch_rate;
}

bool review_slip(const F11Sense& m, const F11Law& before, const SlipReview& in,
                 const OtSlipReport& report) noexcept
{
    if (!bounded(in.lateral_mps2, 1.4) || !bounded(in.acceleration_mps2, 3.) ||
        !bounded(in.wind_correction_rad_s, .015) || !valid_slip_report(report))
        return false;
    double attitude[3]{}, relative[3]{}, air[3]{};
    euler11(m.nav.q, attitude);
    for (unsigned i = 0; i < 3u; ++i)
        relative[i] = m.nav.v[i] - m.wind[i];
    rotate11(m.nav.q, relative, true, air);
    const auto beta = rm11_atan2(air[1], fmax(1., rm11_hypot(air[0], air[2])));
    const OtTrackSample ground{
        .vn = m.nav.v[0], .ve = m.nav.v[1], .wind_n = m.wind[0], .wind_e = m.wind[1]};
    const double forward = in.flags & OT_WIND_LIMIT ? 0. : in.acceleration_mps2;
    const bool gap = before.wing.started && before.wing.frame + 1u != in.frame;
    if (gap != bool(in.flags & OT_FRAME_GAP))
        return false;
    const SlipInput x{.frame = in.frame,
                      .beta_rad = beta,
                      .bank_rad = attitude[0],
                      .pitch_rad = attitude[1],
                      .body_q_rad_s = m.nav.omega[1],
                      .body_r_rad_s = m.nav.omega[2],
                      .airspeed_mps = m.speed,
                      .density_kg_m3 = m.density,
                      .heading_blend = in.heading_blend,
                      .turn_rate_rad_s = coordinated_yaw_rate(ground, in.lateral_mps2, forward) +
                                         in.wind_correction_rad_s,
                      .previous_yaw_residual_nm = before.residual[3],
                      .enabled = !m.fixed_heading &&
                                 permitted(in.flags, in.flow_limited, in.corridor_held),
                      .frame_gap = gap,
                      .repeated_feedback = in.repeated};
    auto history = before.wing.slip;
    OtSlipReport rebuilt{};
    return slip_damper(history, x, rebuilt) && same(rebuilt, report);
}
} // namespace wing
#endif
