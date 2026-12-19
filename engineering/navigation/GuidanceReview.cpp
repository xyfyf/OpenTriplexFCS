// SPDX-License-Identifier: GPL-3.0-or-later
// 发布前复核 / Match staged guidance to the winning sensor lane.
#include "GuidanceReview.hpp"
#include "FinalApproach.hpp"
#include "TangentBrake.hpp"
#include "Reload.hpp"
#include "YawReference.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
bool review_yaw(const F11YawHistory& prior_yaw, const F11YawHistory& yaw,
                const FlightOutput& out) noexcept
{
    constexpr double pi = 2. * F11_HALF_PI;
    if (prior_yaw.active > 1u || yaw.active != 1u || yaw.frame != out.frame ||
        !(std::abs(yaw.yaw_rad) <= pi) || !(yaw.heading_blend >= 0. && yaw.heading_blend <= 1.) ||
        yaw.yaw_rad != out.yaw_rad || yaw.heading_blend != out.heading_weight ||
        !(std::abs(out.wing.yaw_rate_rad_s) <= maximum_yaw_rate_rad_s))
        return false;
    if (prior_yaw.active) {
        if (prior_yaw.frame + 1u != out.frame || !(std::abs(prior_yaw.yaw_rad) <= pi) ||
            !(prior_yaw.heading_blend >= 0. && prior_yaw.heading_blend <= 1.))
            return false;
        const double delta = std::remainder(out.yaw_rad - prior_yaw.yaw_rad, 4. * F11_HALF_PI);
        if (!(std::abs(delta) <= maximum_yaw_rate_rad_s * F11_DT + 1.e-12))
            return false;
    } else if (prior_yaw.frame || prior_yaw.yaw_rad != 0. || prior_yaw.heading_blend != 0.)
        return false;
    return true;
}

namespace
{
bool tangent_stop(const OtCursor& route, const LaneSample& sample, const FlightOutput& out) noexcept
{
    const auto lane = out.selected_lane;
    const auto& r = out.wing.reload;
    const bool returning = out.mode == OT_RELOAD || out.mode == OT_DECELERATE;
    const auto& t = out.tangent;
    const auto& ref = route.tangent;
    const bool hold = out.route_phase == OT_HOLD;
    const bool peer = t.flags & OT_TANGENT_PEER_PAUSE;
    const bool local = returning && reload_blocks_braking(r) &&
                       (ref.speed_mps > 0. || ref.acceleration_mps2 != 0.);
    const double north = std::cos(route.heading), east = std::sin(route.heading);
    const auto& v = sample.navigation.velocity_mps;
    const auto& p = sample.navigation.position_m;
    const double progress = (p.north - route.anchor_n) * north + (p.east - route.anchor_e) * east;
    OtBrake stop{};
    if (!ot_brake(route.entry_speed, route.entry_accel, 0., &stop) ||
        t.remaining_m != stop.stop_distance - progress ||
        t.along_mps != v.north * north + v.east * east || bool(t.flags & OT_TANGENT_HOLD) != hold ||
        bool(t.flags & OT_TANGENT_RESHAPED) != bool(ref.reshaped) ||
        bool(t.flags & OT_TANGENT_RESTRICTED) != bool(ref.restricted) ||
        bool(t.flags & OT_TANGENT_PAUSED) != (local || peer) ||
        (peer && (local || !(out.realigned_mask & (1u << lane)))) ||
        ref.shortage_samples != t.shortage_samples || ref.speed_mps != t.speed_mps ||
        t.speed_mps != out.target_ground_speed_mps ||
        ref.acceleration_mps2 != t.acceleration_mps2 ||
        ref.hold_acceleration_mps2 != t.hold_acceleration_mps2 ||
        out.target_acceleration_mps2 != (hold ? t.hold_acceleration_mps2 : t.acceleration_mps2))
        return false;
    return true;
}

bool planned_stop(const OtPlan& plan, const OtCursor& route, const LaneSample& sample,
                  const FlightOutput& out) noexcept
{
    const auto lane = out.selected_lane;
    const auto& r = out.wing.reload;
    const bool returning = out.mode == OT_RELOAD || out.mode == OT_DECELERATE;
    const auto& ref = route.approach;
    if (route.leg + 1u != plan.count || route.diverted || plan.loiter_radius != 0. ||
        !valid_approach(plan.approach, plan.speed))
        return false;
    const auto& leg = plan.leg[route.leg];
    const auto& p = sample.navigation.position_m;
    const auto& v = sample.navigation.velocity_mps;
    const double north = std::cos(leg.start_course), east = std::sin(leg.start_course);
    const double progress = (p.north - leg.path.north) * north + (p.east - leg.path.east) * east;
    const double along = v.north * north + v.east * east;
    const auto stop =
        stopping_distance(plan.approach, std::max(0., along), ref.measured_braking_mps2);
    const auto gate = stopping_distance(plan.approach, std::max(plan.speed, along));
    if (!stop || !gate || leg.path.kind != OT_LINE || out.approach.along_mps != along ||
        bool(out.approach.flags & OT_APPROACH_FAST) !=
            (along > plan.speed + plan.approach.speed_margin_mps) ||
        out.approach.remaining_m != leg.length - progress ||
        out.approach.measured_braking_mps2 != ref.measured_braking_mps2 ||
        out.approach.motion_m != stop->motion_m || out.approach.stopping_m != stop->total_m ||
        out.approach.gate_m != gate->total_m + hover_capture_m)
        return false;
    // Before braking, a selected speed may differ from the nominal
    // speed used by the distance monitor. Check each in its own domain.
    if (!ref.active)
        return out.route_phase == OT_ENROUTE && out.approach.reference_speed_mps == plan.speed;
    const bool paused = out.approach.flags & OT_APPROACH_PAUSED;
    const bool peer = out.approach.flags & OT_APPROACH_PEER_PAUSE;
    const bool local = returning && reload_blocks_braking(r) && ref.speed_mps > 0.;
    if (ref.last_along_mps != along || ref.speed_mps != out.target_ground_speed_mps ||
        ref.speed_mps != out.approach.reference_speed_mps ||
        ref.braking_mps2 != out.approach.braking_mps2 ||
        ref.shortage_samples != out.approach.shortage_samples ||
        bool(ref.restricted) != bool(out.approach.flags & OT_APPROACH_RESTRICTED) ||
        (out.route_phase == OT_BRAKE && out.target_acceleration_mps2 != -ref.braking_mps2) ||
        (out.route_phase == OT_HOLD &&
         out.target_acceleration_mps2 != ref.hold_acceleration_mps2) ||
        paused != (local || peer) || (peer && (local || !(out.realigned_mask & (1u << lane)))))
        return false;
    return true;
}
} // namespace

bool review_stop(const OtPlan& plan, const OtCursor& cursor, const LaneSample& sample,
                 const FlightOutput& out) noexcept
{
    if (out.selected_lane >= lane_count || !sample.qualified || sample.frame != out.frame ||
        plan.count > OT_MAX_LEGS || cursor.leg >= plan.count || cursor.phase > OT_HOLD ||
        cursor.started > 1u || cursor.diverted > 1u || out.diverted != bool(cursor.diverted) ||
        cursor.approach.active > 1u || cursor.tangent.active > 1u ||
        out.route_phase != cursor.phase || out.leg != cursor.leg ||
        (out.tangent.flags && out.approach.flags))
        return false;
    // Departure hold runs before route activation. Once active the
    // cursor must come from this lane's observation at this release.
    if (cursor.started ? cursor.frame != out.frame
                       : (cursor.phase != OT_DEPART || cursor.leg || plan.entry != OT_FROM_HOVER))
        return false;
    if (cursor.diverted && !cursor.tangent.active)
        return false;
    if (bool(out.approach.flags & OT_APPROACH_ACTIVE) != bool(cursor.approach.active) ||
        bool(out.tangent.flags & OT_TANGENT_ACTIVE) != bool(cursor.tangent.active) ||
        bool(out.route_phase >= OT_BRAKE) !=
            bool(cursor.approach.active || cursor.tangent.active) ||
        !valid_approach_report(out.approach) || !valid_tangent_report(out.tangent))
        return false;
    if (out.tangent.flags)
        return tangent_stop(cursor, sample, out);
    const bool monitoring = cursor.phase == OT_ENROUTE && cursor.leg + 1u == plan.count &&
                            plan.loiter_radius == 0. && plan.approach.deceleration_mps2 != 0.;
    if (bool(out.approach.flags) != (monitoring || bool(cursor.approach.active)))
        return false;
    if (out.approach.flags)
        return planned_stop(plan, cursor, sample, out);
    return true;
}
} // namespace opentriplex
