// SPDX-License-Identifier: GPL-3.0-or-later
// 独立核对每一路的预报和操纵方向。Never infer a peer's correction
// from the winner's bank, acceleration or heading schedule.
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "WindVote.hpp"
#include "FlightController.hpp"
#include "WindReview.hpp"
#include "WindResponse.hpp"

namespace opentriplex
{
F11WindWitness wind_witness(const OtWingCommand& y, double accel) noexcept
{
    return {.valid = 1u,
            .mode = y.mode,
            .flags = y.flags,
            .blend = y.blend,
            .lateral_blend = y.lateral_blend,
            .heading_blend = y.heading_blend,
            .course_rad = y.track.course,
            .lateral_mps2 = y.track.lateral,
            .longitudinal_mps2 = accel,
            .vertical_mps2 = y.vertical_accel,
            .lateral_limit_mps2 = y.lateral_limit,
            .requested_yaw_rad_s = y.wind_response.requested_yaw_rad_s,
            .correction_rad_s = y.wind_response.correction_rad_s};
}

bool same_wind_witness(const F11WindWitness& a, const F11WindWitness& b) noexcept
{
    return a.valid == b.valid && a.mode == b.mode && a.flags == b.flags && a.blend == b.blend &&
           a.lateral_blend == b.lateral_blend && a.heading_blend == b.heading_blend &&
           a.course_rad == b.course_rad && a.lateral_mps2 == b.lateral_mps2 &&
           a.longitudinal_mps2 == b.longitudinal_mps2 && a.vertical_mps2 == b.vertical_mps2 &&
           a.lateral_limit_mps2 == b.lateral_limit_mps2 &&
           a.requested_yaw_rad_s == b.requested_yaw_rad_s &&
           a.correction_rad_s == b.correction_rad_s;
}

bool review_wind_vote(const F11Sense& sample, const OtWing& before, const F11WindWitness& w,
                      const FlightOutput& out, bool heading_selected, bool selected) noexcept
{
    const auto& report = out.wing;
    if (!wing::valid_wind_response(report.wind_response, report.slip.base_rad_s))
        return false;
    OtWingCommand local{};
    if (!wing::rebuild_wind(sample, before, out.frame, w, heading_selected, local,
                            out.envelope.limits()))
        return false;

    OtWingCommand issued{};
    issued.mode = out.mode;
    issued.flags = out.protection_flags;
    issued.blend = out.energy_weight;
    issued.lateral_blend = out.bank_weight;
    issued.heading_blend = out.heading_weight;
    issued.track.course = report.path_course_rad;
    issued.track.lateral = report.lateral_mps2;
    issued.lateral_limit = report.lateral_limit_mps2;
    issued.vertical_accel = report.vertical_accel_mps2;
    issued.wind_response = report.wind_response;
    if (!selected)
        return wing::compatible_wind(issued.wind_response, local.wind_response) &&
               wing::respects_forecast(issued, local);
    return same_wind_witness(w, wind_witness(issued, out.target_acceleration_mps2)) &&
           wing::same_wind_response(report.wind_response, local.wind_response) &&
           report.slip.base_rad_s == local.track.yaw_rate && report.lift_ratio == local.reserve &&
           report.forecast_axial_mps == local.load.forecast_axial_mps &&
           report.forecast_lift_ratio == local.load.forecast_reserve &&
           report.available_lift_mps2 == local.load.available_mps2 &&
           report.climb_limit_mps2 == local.load.climb_limit_mps2;
}
} // namespace opentriplex
#endif
