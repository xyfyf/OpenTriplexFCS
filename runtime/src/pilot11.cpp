// SPDX-License-Identifier: GPL-3.0-or-later
// 单帧入口 / Start here for the three-lane route controller.
#include "PilotCycle.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "ThrustBounds.hpp"
#include "DepartureInternal.hpp"
#include "AttitudeCommand.hpp"
#include "RateSchedule.hpp"
#include "wing_internal.h"
#include "tilt_internal.h"
#include <string.h>
using namespace opentriplex::pilot;

unsigned f11_pilot_init(F11Pilot *state, const OtRoute *route, const F11Actuators *previous,
                        uint32_t initial_frame)
{
    if (!state || !route || !f11_bounds(previous))
        return OT_PLAN_INPUT;
    OtPlan plan;
    unsigned result = ot_plan(route, &plan);
    if (result != OT_PLAN_OK)
        return result;
    for (unsigned j = 0; j < 6; ++j) {
        if (fabs(previous->tilt[j] - previous->tilt[0]) > 1.e-9)
            return OT_PLAN_INPUT;
        if (plan.entry == OT_FROM_HOVER ? previous->tilt[j] > .05 : previous->tilt[j] < 1.46)
            return OT_PLAN_INPUT;
    }
    const F11Actuators last = *previous;
    memset(state, 0, sizeof *state);
    state->plan = plan;
    state->previous = last;
    state->next = initial_frame;
    state->active = 1u;
    return OT_PLAN_OK;
}

// A voter change cannot silently create a new first yaw sample. The
// shared history must be the result of a lane on the last accepted frame.
static bool valid_attitude_history(const F11Pilot& pilot)
{
    const auto& h = pilot.attitude;
    const bool enabled = pilot.plan.attitude_limits.roll_accel_rad_s2 > 0.;
    if (!wing::valid_attitude_limits(pilot.plan.attitude_limits) ||
        !opentriplex::valid_attitude_history(h) || pilot.last_selected >= 3u ||
        bool(h.active) != (enabled && pilot.yaw.active))
        return false;
    const auto& selected = pilot.lane[pilot.last_selected].control;
    return opentriplex::same_attitude_history(h, selected.attitude) &&
           (!h.active || (h.frame + 1u == pilot.next && h.roll.angle_rad == selected.roll_ref &&
                          h.pitch.angle_rad == selected.pitch_ref));
}
static bool valid_yaw_history(const F11Pilot& pilot)
{
    const auto& yaw = pilot.yaw;
    const auto& rates = pilot.rate_history;
    if (!opentriplex::valid_rate_schedule(pilot.plan.rate_schedule) ||
        !opentriplex::valid_rate_history(rates) ||
        bool(rates.active) != (pilot.plan.rate_schedule.full_pa > 0. && yaw.active) ||
        (rates.active && rates.frame + 1u != pilot.next))
        return false;
    if (pilot.last_selected >= 3u || yaw.active > 1u ||
        (yaw.active && yaw.frame + 1u != pilot.next) ||
        !valid(yaw.yaw_rad, -2. * F11_HALF_PI, 2. * F11_HALF_PI) ||
        !valid(yaw.heading_blend, 0., 1.))
        return false;
    if (!yaw.active) {
        for (const auto& lane : pilot.lane)
            if (lane.control.yaw.active)
                return false;
        return !pilot.last_selected && !pilot.last_votes && !yaw.frame && yaw.yaw_rad == 0. &&
               yaw.heading_blend == 0.;
    }
    const auto& selected = pilot.lane[pilot.last_selected];
    const auto& local = selected.control.yaw;
    const auto& director = selected.director;
    return opentriplex::same_rate_history(rates, selected.control.rate_history) &&
           local.active == 1u && local.frame == yaw.frame && local.yaw_rad == yaw.yaw_rad &&
           local.heading_blend == yaw.heading_blend && director.frame == yaw.frame &&
           pair(pilot.last_votes) && (pilot.last_votes & (1u << pilot.last_selected)) &&
           !(pilot.quarantine & pilot.last_votes) &&
           (!director.wind_active ||
            (director.wind_active == 1u && director.axes == OT_SPEED_AXIS &&
             valid(director.speed_mps, 40., 75.) && valid(director.acceleration_mps2, -1.2, 1.2)));
}

unsigned f11_pilot_step(F11Pilot *s, const F11PilotInput *sample, F11PilotOutput *out)
{
    if (!s || !sample || !out || s->active != 1u || s->quarantine > 7u || s->brake > 1u ||
        s->consecutive_limited > 40u || sample->valid > 7u || sample->brake > 1u ||
        sample->reused_feedback > 7u || !valid(s->hold_acceleration_mps2, -.8, .8) ||
        s->approach.active > 1u || s->tangent.active > 1u || s->tangent.reshaped > 1u ||
        (s->approach.active && s->tangent.active) || !f11_bounds(&s->previous) ||
        !valid_yaw_history(*s) || !valid_attitude_history(*s) ||
        !valid_rotor_reference(sample->rotor) ||
        !opentriplex::valid_thrust_bounds(s->previous, sample->thrust_limits))
        return F11_PILOT_INPUT;
    if (sample->frame != s->next)
        return F11_PILOT_SEQUENCE;
    for (unsigned i = 0; i < 3; ++i)
        if (s->lane[i].healthy > 19u)
            return F11_PILOT_INPUT;

    Cycle frame{*s, *sample};
    // 1. PilotLane.cpp   每路检查输入，按实测位置推进航线。
    if (const auto status = frame.prepare(); status != F11_PILOT_OK)
        return status;
    // 2. PilotGates.cpp  协调阶段切换，逐路计算和复核控制指令。
    if (const auto status = frame.compute(); status != F11_PILOT_OK)
        return status;
    // 3. PilotVote.cpp   处理隔离和重入，选择一套完整指令。
    if (const auto status = frame.vote(); status != F11_PILOT_OK)
        return status;
    // 4. 每条支持通道都根据同一条获选指令重新计算自己的积分反馈。
    if (!frame.track_issued())
        return F11_PILOT_CONTROL;
    // 5. 仅在表决和反馈复核成功后更新状态。拒绝的帧不消耗历史。
    frame.commit(*s, *out);
    return F11_PILOT_OK;
}

void Cycle::commit(F11Pilot& state, F11PilotOutput& output) const
{
    const auto *chosen = &candidates[ballot.selected];
    const auto& request = chosen->target.request;
    const bool forward = request.intent == OT_OUTBOUND || request.intent == OT_CRUISE;
    const unsigned carried = forward && ballot.votes == state.last_votes ? carry(state, input) : 0u;
    const F11PilotOutput reply = {.frame = state.next,
                                  .sensed = sensed,
                                  .computed = computed,
                                  .votes = ballot.votes,
                                  .selected = ballot.selected,
                                  .quarantine = quarantine,
                                  .brake = brake,
                                  .gate_rule = gate,
                                  .realigned = realigned,
                                  .target = chosen->target,
                                  .action = chosen->action,
                                  .guidance = chosen->guidance,
                                  .resynchronized = resynchronized & computed,
                                  .feedback = feedback,
                                  .carried_readback = carried};
    state.pending_readback = 0u;
    state.pending_launch = 0u;
    const unsigned fresh = ballot.votes & ~input.reused_feedback;
    if (request.await_readback_pair && !brake && !input.envelope.hold &&
        ballot.votes != 7u && fresh && !pair(fresh) &&
        !(chosen->action.wing.flags & (OT_RETURN_LATCH | OT_TRANSFER_PAUSED))) {
        const unsigned i = fresh == 1u ? 0u : fresh == 2u ? 1u : 2u;
        state.pending_readback = fresh;
        const auto count = state.lane[i].route.launch.stable_samples;
        state.pending_launch = count + 1u == opentriplex::departure::release_dwell &&
                               next[i].route.launch.stable_samples == count;
        state.pending_measurement = input.lane[i].feedback;
    }
    memcpy(state.lane, next, sizeof next);
    state.previous = chosen->action.command;
    state.yaw = next[ballot.selected].control.yaw;
    state.attitude = next[ballot.selected].control.attitude;
    state.rate_history = next[ballot.selected].control.rate_history;
    state.last_selected = ballot.selected;
    state.last_votes = ballot.votes;
    const auto& departure = chosen->target.launch;
    state.hold_acceleration_mps2 = 0.;
    if (state.plan.launch.max_lead_mps > 0. && input.rotor.stage == F11_DEPARTURE_HOLD)
        state.hold_acceleration_mps2 = chosen->target.acceleration;
    state.launch = {};
    if (departure.flags & OT_LAUNCH_CAPTURE) {
        state.hold_acceleration_mps2 = departure.acceleration_mps2;
        state.launch = {1u, 0., 0.};
    } else if ((departure.flags & OT_LAUNCH_ACTIVE) &&
               !(departure.flags & (OT_LAUNCH_ABORT | OT_LAUNCH_ACQUIRED)))
        state.launch = {1u, departure.reference_mps, departure.acceleration_mps2};
    const auto& final = next[ballot.selected].route.approach;
    state.approach = {final.active, final.speed_mps, final.braking_mps2,
                      final.hold_acceleration_mps2};
    const auto& tangent = next[ballot.selected].route.tangent;
    state.tangent = {tangent.active, tangent.reshaped, tangent.speed_mps, tangent.acceleration_mps2,
                     tangent.hold_acceleration_mps2};
    state.quarantine = quarantine;
    state.brake = brake;
    state.consecutive_limited = limited;
    ++state.next;
    output = reply;
}
#endif
