// SPDX-License-Identifier: GPL-3.0-or-later
// 候选通道提供整套指令，支持通道提供几何和动力约束。不能借用对方的余量。
#include "PilotCycle.hpp"
#if defined(OT_RATE_PID) && OT_RATE_PID
namespace opentriplex::pilot
{
namespace
{
bool matching_floors(const MomentContext& a, const MomentContext& b)
{
    return a.floor.roll_nm == b.floor.roll_nm && a.floor.pitch_nm == b.floor.pitch_nm &&
           a.floor.yaw_nm == b.floor.yaw_nm && a.floor.coupled == b.floor.coupled &&
           a.support_fraction == b.support_fraction;
}

bool needs_clearance(const Candidate& c)
{
    if ((c.action.wing.reload.flags & OT_RELOAD_RELEASE) ||
        (c.target.launch.flags & OT_LAUNCH_ACQUIRED))
        return true;
    const unsigned intent = c.target.request.intent;
    return (intent == OT_OUTBOUND || intent == OT_CRUISE) &&
           !(c.action.wing.flags & OT_RETURN_LATCH) && !c.action.moment_hold;
}
} // namespace

bool moment_clearance(const Candidate& proposal, const Candidate& supporter)
{
    if (!matching_floors(proposal.moment_context, supporter.moment_context))
        return false;
    if (supporter.moment_context.floor.roll_nm == 0.)
        return true;
    if (!supporter.observation || supporter.action.moment_hold)
        return false;
    const auto& command = proposal.action.command;
    if (m11_commands_equal(&command, &supporter.action.command))
        return supporter.action.moments.status == F11_MOMENT_SOLVED &&
               !moment_short(supporter.action.moments);
    const auto check = assess_moments(*supporter.observation, supporter.moment_context, command);
    return check && check->status == F11_MOMENT_SOLVED && !moment_short(*check);
}

bool supports_moments(const Candidate& proposal, const Candidate& supporter)
{
    // Only a consistent hold may commit a held control history. In the
    // final pair a failed crossing can request one common conservative retry.
    if (!matching_floors(proposal.moment_context, supporter.moment_context) ||
        proposal.action.moment_hold != supporter.action.moment_hold)
        return false;
    if (!needs_clearance(proposal) && !needs_clearance(supporter))
        return true; // no veto of reverse movement or stabilizing control
    return moment_clearance(proposal, supporter);
}
} // namespace opentriplex::pilot
#endif
