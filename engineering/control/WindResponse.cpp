// SPDX-License-Identifier: GPL-3.0-or-later
#include "WindResponse.hpp"
#include "WindKinematics.hpp"
#include "WindTrend.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace wing
{
namespace
{
constexpr double max_correction = .015; // rad/s
constexpr double growth_per_frame = .06 * dt;
constexpr double max_rate_difference = .75; // m/s^2, Euclidean, between two timed estimates

std::array<double, 3> rates(const OtWindTrend& trend) noexcept
{
    return {trend.rate_mps2[0], trend.rate_mps2[1], trend.rate_mps2[2]};
}

bool active(const OtWindResponse& report) noexcept
{
    return report.trend.flags & OT_WIND_TREND_ACTIVE;
}

double limit_growth(double previous, double goal) noexcept
{
    // 失去依据时立即撤销。反向从零起步，不延续旧方向。
    // Never preserve an old correction beyond the current request.
    if (goal == 0.)
        return 0.;
    const double starting = goal * previous > 0. ? std::abs(previous) : 0.;
    return std::copysign(std::min(std::abs(goal), starting + growth_per_frame), goal);
}
} // namespace

double gust_reserve(const OtWingCommand& y) noexcept
{
    const auto& r = y.wind_response;
    if (!active(r) || y.mode != OT_WING || y.blend <= 0. || y.tas < 25. ||
        (y.flags & (OT_RETURN_LATCH | OT_FRAME_GAP | OT_NO_AUTHORITY)))
        return 0.;
    // Reserve only the loss not yet visible in the pitot derivative.
    // Use the same 750 ms horizon as the bank/climb lift forecast.
    const double unseen = std::min(0., r.tas_axial_rate_mps2) - r.forecast_rate_mps2;
    const double urgency = 1. - ramp(y.load.forecast_reserve, lift_margin, acquisition_margin);
    return urgency * std::clamp(.75 * unseen, 0., 3.);
}

bool wind_steering_permitted(const OtWingInput& x, const OtWingCommand& y) noexcept
{
    // Heading selection already converts an air direction to a ground path.
    // The track controller alone needs to follow a changing wind triangle.
    constexpr unsigned inhibit = OT_WIND_LIMIT | OT_OUTSIDE_PATH | OT_NO_AUTHORITY | OT_FRAME_GAP |
                                 OT_LIFT_FORECAST | OT_ROTOR_SHORTFALL | OT_RETURN_LATCH |
                                 OT_TRANSFER_PAUSED | OT_FLOW_CAUTION | OT_FLOW_LIMIT |
                                 OT_CORRIDOR_HELD | OT_ALLOCATION_LIMIT;
    return active(y.wind_response) && !x.degraded && x.gyro_valid &&
           x.request.intent != OT_INHIBIT && !x.request.pause_transfer && !x.request.wind_blocked &&
           !x.request.heading_selected &&
           (x.request.heading_limit == 0. || x.request.heading_limit == pi) && x.airspeed >= 25. &&
           y.mode == OT_WING && y.heading_blend > 0. && y.track.along > 0. &&
           !(y.flags & inhibit) && !y.flow.limiting && !y.corridor.history.held;
}

bool observe_wind(OtWindHistory& history, const OtWingInput& x, bool gap,
                  OtWindResponse& report) noexcept
{
    // 采样时钟可以保持，控制时钟不能冻结。重放同一发布时刻不能使修正继续增大。
    // The estimator allows an idempotent read. A control step consumes a
    // new release, even if that release still carries the same wind word.
    if (x.wind_stamp.valid && history.last.valid &&
        x.wind_stamp.release_us == history.last.release_us)
        return false;
    const double wind[3] = {x.track.wind_n, x.track.wind_e, x.wind_down};
    OtWindResponse measured{};
    auto next = history;
    if (!opentriplex::wind_trend(next, x.wind_stamp, wind, gap, measured.trend))
        return false;
    if (active(measured)) {
        const auto rate =
            opentriplex::axial_wind_rate(rates(measured.trend), x.pitch, x.heading_rad);
        if (!rate)
            return false;
        measured.axial_rate_mps2 = *rate;
    }
    history = next;
    report = measured;
    return true;
}

bool update_wind_heading(double& previous, const OtWingInput& x, OtWingCommand& y) noexcept
{
    auto& report = y.wind_response;
    const double forward = (y.flags & OT_WIND_LIMIT) ? 0. : x.accel_sp;
    report.base_yaw_rad_s = coordinated_yaw_rate(x.track, y.track.lateral, forward);
    report.requested_yaw_rad_s = 0.;
    if (wind_steering_permitted(x, y)) {
        const opentriplex::WindMotion motion{.wind_rate_mps2 = rates(report.trend),
                                             .bank_rad = x.bank,
                                             .pitch_rad = x.pitch,
                                             .heading_rad = x.heading_rad,
                                             .wind_n_mps = x.track.wind_n,
                                             .wind_e_mps = x.track.wind_e,
                                             .ground_n_mps = x.track.vn,
                                             .ground_e_mps = x.track.ve,
                                             .lateral_mps2 = y.track.lateral,
                                             .longitudinal_mps2 = forward};
        const auto result = opentriplex::wind_kinematics(motion);
        if (!result || result->base_yaw_rad_s != report.base_yaw_rad_s ||
            result->axial_rate_mps2 != report.axial_rate_mps2)
            return false;
        report.requested_yaw_rad_s = result->yaw_correction_rad_s;
    }
    report.correction_rad_s = limit_growth(previous, report.requested_yaw_rad_s);
    y.track.yaw_rate = report.base_yaw_rad_s + report.correction_rad_s;
    previous = report.correction_rad_s;
    return valid_wind_response(report, y.track.yaw_rate);
}

bool valid_wind_response(const OtWindResponse& r, double coordinated) noexcept
{
    const double loss = std::min({0., r.tas_axial_rate_mps2, r.axial_rate_mps2});
    return ok(r.gust_reserve_mps, 0., 3.) && (active(r) || r.gust_reserve_mps == 0.) &&
           opentriplex::valid_wind_trend(r.trend) && bounded(r.axial_rate_mps2, 4. + 1.e-12) &&
           bounded(r.tas_axial_rate_mps2, 8.) && r.forecast_rate_mps2 == loss &&
           bounded(r.base_yaw_rad_s, .09) && bounded(r.requested_yaw_rad_s, max_correction) &&
           bounded(r.correction_rad_s, std::abs(r.requested_yaw_rad_s)) &&
           r.correction_rad_s * r.requested_yaw_rad_s >= 0. &&
           (r.requested_yaw_rad_s == 0. ||
            std::abs(r.correction_rad_s) >=
                std::min(growth_per_frame, std::abs(r.requested_yaw_rad_s))) &&
           (active(r) || (r.axial_rate_mps2 == 0. && r.requested_yaw_rad_s == 0.)) &&
           bounded(coordinated, .09) && coordinated == r.base_yaw_rad_s + r.correction_rad_s;
}

bool same_wind_response(const OtWindResponse& a, const OtWindResponse& b) noexcept
{
    return a.gust_reserve_mps == b.gust_reserve_mps &&
           opentriplex::same_wind_trend(a.trend, b.trend) &&
           a.axial_rate_mps2 == b.axial_rate_mps2 &&
           a.tas_axial_rate_mps2 == b.tas_axial_rate_mps2 &&
           a.forecast_rate_mps2 == b.forecast_rate_mps2 && a.base_yaw_rad_s == b.base_yaw_rad_s &&
           a.requested_yaw_rad_s == b.requested_yaw_rad_s &&
           a.correction_rad_s == b.correction_rad_s;
}

bool compatible_wind(const OtWindResponse& a, const OtWindResponse& b) noexcept
{
    if (!active(a) || !active(b))
        return true;
    const auto& x = a.trend.rate_mps2;
    const auto& y = b.trend.rate_mps2;
    return std::hypot(std::hypot(x[0] - y[0], x[1] - y[1]), x[2] - y[2]) <= max_rate_difference &&
           a.correction_rad_s * b.correction_rad_s >= 0.;
}

bool respects_forecast(const OtWingCommand& proposal, const OtWingCommand& supporter) noexcept
{
    const auto& a = proposal.wind_response;
    const auto& b = supporter.wind_response;
    if (a.gust_reserve_mps > 0. && (!active(b) || b.axial_rate_mps2 >= 0.))
        return false;
    if (!active(a) && !active(b))
        return true;
    // A single timed estimate cannot add steering authority or relax a
    // supporting lane's forecast. A smaller feasible command may still win.
    if (a.correction_rad_s != 0. &&
        (!active(b) || a.correction_rad_s * b.requested_yaw_rad_s <= 0. ||
         std::abs(a.correction_rad_s) > std::abs(b.correction_rad_s)))
        return false;
    if ((supporter.flags & OT_LIFT_FORECAST) && !(proposal.flags & OT_LIFT_FORECAST))
        return false;
    if (b.forecast_rate_mps2 >= std::min(0., b.tas_axial_rate_mps2))
        return true;
    return (supporter.blend == 0. || proposal.vertical_accel <= supporter.load.climb_limit_mps2) &&
           (supporter.lateral_blend == 0. ||
            std::abs(proposal.track.lateral) <= supporter.lateral_limit);
}
} // namespace wing
