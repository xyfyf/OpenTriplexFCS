// SPDX-License-Identifier: GPL-3.0-or-later
// 两路保护协商 / One whole proposal must satisfy both constraints.
// There is no blending or clipping after the allocation check.
#include "ProtectionVote.hpp"
#include <cmath>

namespace wing
{
namespace
{
constexpr double climb_tolerance = .20;        // m/s
constexpr double acceleration_tolerance = .25; // m/s^2

Preference choose(bool first, bool second) noexcept
{
    if (first == second)
        return Preference::Either;
    return first ? Preference::First : Preference::Second;
}

Preference energy(const OtWingCommand& a, const OtWingCommand& b) noexcept
{
    const auto& x = a.energy_guard;
    const auto& y = b.energy_guard;
    if (!x.history.held && !y.history.held)
        return Preference::Either;
    if (!x.history.active || !y.history.active ||
        std::abs(x.permitted_mps - y.permitted_mps) > climb_tolerance ||
        std::abs(a.vertical_accel - b.vertical_accel) > acceleration_tolerance)
        return Preference::Conflict;
    // A held ceiling must be obeyed by the chosen command regardless
    // of which lane saw its thirtieth observation first.
    const bool allowed_a = !y.history.held || x.permitted_mps <= y.history.ceiling_mps;
    const bool allowed_b = !x.history.held || y.permitted_mps <= x.history.ceiling_mps;
    if (!allowed_a && !allowed_b)
        return Preference::Conflict;
    if (allowed_a != allowed_b)
        return choose(allowed_a, allowed_b);
    if (x.history.held != y.history.held)
        return choose(x.history.held, y.history.held);
    if (x.limiting || y.limiting)
        return choose(x.permitted_mps < y.permitted_mps, y.permitted_mps < x.permitted_mps);
    return Preference::Either;
}

bool satisfies(const OtCorridorReport& limit, double command) noexcept
{
    if (!limit.corrected)
        return true;
    return limit.original_mps2 > limit.boundary_mps2 ? command <= limit.boundary_mps2
                                                     : command >= limit.boundary_mps2;
}

Preference lateral(const OtCorridorReport& x, const OtCorridorReport& y) noexcept
{
    if (!x.history.held && !y.history.held)
        return Preference::Either;
    if (!x.active || !y.active ||
        std::abs(x.command_mps2 - y.command_mps2) > acceleration_tolerance ||
        (x.corrected && y.corrected &&
         (x.original_mps2 > x.boundary_mps2) != (y.original_mps2 > y.boundary_mps2)))
        return Preference::Conflict;
    const bool allowed_a = satisfies(y, x.command_mps2);
    const bool allowed_b = satisfies(x, y.command_mps2);
    if (!allowed_a && !allowed_b)
        return Preference::Conflict;
    if (allowed_a != allowed_b)
        return choose(allowed_a, allowed_b);
    if (bool(x.reasons) != bool(y.reasons))
        return choose(x.reasons != 0, y.reasons != 0);
    return choose(x.history.held, y.history.held);
}
} // namespace

Preference compare_protection(const OtWingCommand& a, const OtWingCommand& b,
                              bool two_remaining) noexcept
{
    constexpr unsigned guard_bits = OT_ENERGY_DEFICIT | OT_CORRIDOR_HELD | OT_CORRIDOR_RESTRICTED;
    if (!two_remaining && ((a.flags ^ b.flags) & guard_bits))
        return Preference::Conflict;
    const auto climb = energy(a, b);
    const auto steer = lateral(a.corridor, b.corridor);
    if (climb == Preference::Conflict || steer == Preference::Conflict ||
        (climb != Preference::Either && steer != Preference::Either && climb != steer))
        return Preference::Conflict;
    return climb != Preference::Either ? climb : steer;
}
} // namespace wing
