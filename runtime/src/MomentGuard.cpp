// SPDX-License-Identifier: GPL-3.0-or-later
// 先确认六个独立的备选分配，再允许倾转或交接。备选分配从不发给执行器。
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "MomentGuard.hpp"
#include "AxisReserve.hpp"
#include "CombinedMoments.hpp"
#include "CommandFeedback.hpp"
#include "Effectiveness.hpp"
#include "PropulsionAxes.hpp"
#include "tilt_internal.h"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
constexpr double force_roundoff_n = 1.e-8;
constexpr double moment_roundoff_nm = 1.e-6;

bool nominal(const F11Sense& m) noexcept
{
    if (m.layout > 1u || m.unavailable || m.locked_surface || m.supply_lost || m.jammed ||
        m.synchronize || m.retain || m.inhibit_unloading || !f11_bounds(&m.feedback) ||
        !valid(m.winding, 0., .70) || !valid(m.speed, 0., 100.) || !valid(m.density, .7, 1.5) ||
        !valid(m.mass, 1600., 3000.) || !valid(m.wing_fraction, -1., 2.))
        return false;
    for (double distance : m.cg)
        if (!valid(distance, -.35, .35))
            return false;
    return true;
}

// The moment arms refer to the current tilt. For the lift inequality
// use the worse endpoint per station so a slower nacelle need not move
// in synchrony with its neighbours. The only interior extremum is a peak.
std::optional<StationValues> minimum_projection(const F11Sense& m, const F11Actuators& cmd) noexcept
{
    const auto& q = m.nav.q;
    const Attitude attitude{q[0], q[1], q[2], q[3]};
    StationValues from{}, to{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (cmd.tilt[i] != cmd.tilt[0])
            return std::nullopt;
        from[i] = m.feedback.tilt[i];
        to[i] = cmd.tilt[i];
    }
    const auto measured = propulsion_axes(attitude, from, 0.);
    const auto requested = propulsion_axes(attitude, to, 0.);
    if (!measured || !requested)
        return std::nullopt;
    StationValues up{};
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        up[i] = std::min(measured->up[i], requested->up[i]);
    return up;
}

bool in_box(const F11Problem& p, const EffectorValues& x) noexcept
{
    for (unsigned j = 0; j < F11_EFFECTORS; ++j)
        if (!(p.lo[j] <= x[j] && x[j] <= p.hi[j]))
            return false;
    return true;
}

// Independently reconstruct the force differences with r cross F,
// station reaction and the surface model. Do not trust the LP's row signs.
bool witness(const F11Sense& sample, const F11Actuators& issued, const F11Problem& p,
             const StationValues& up, double required, const EffectorValues& positions,
             const MomentVector& expected) noexcept
{
    if (!in_box(p, positions) ||
        !(std::inner_product(up.begin(), up.end(), positions.begin(), 0.) + force_roundoff_n >=
          required))
        return false;
    auto alternative = issued;
    std::copy_n(positions.begin(), F11_STATIONS, alternative.thrust);
    std::copy_n(positions.begin() + F11_STATIONS, F11_SURFACES, alternative.surface);
    const auto delta = effort_change(sample, issued, alternative);
    if (!delta || std::abs((*delta)[0]) > force_roundoff_n)
        return false;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(std::abs((*delta)[i + 1u] - expected[i]) <= moment_roundoff_nm))
            return false;
    }
    return true;
}

F11MomentBox missing_box(const OtMomentFloor& floor) noexcept
{
    if (!floor.coupled)
        return {};
    return {.active = 1u,
            .short_corners = 255u,
            .floor_nm = {floor.roll_nm, floor.pitch_nm, floor.yaw_nm}};
}

F11MomentReport unavailable(unsigned reason, double required, double protected_up,
                            const OtMomentFloor& floor) noexcept
{
    return {.status = reason,
            .negative_mask = 7u,
            .positive_mask = 7u,
            .required_up_n = required,
            .protected_up_n = protected_up,
            .box = missing_box(floor)};
}

bool checked_box(const F11Sense& m, const F11Actuators& cmd, const F11Problem& p,
                 const StationValues& up, double required, const MomentVector& minimum,
                 const CombinedMoments& box) noexcept
{
    for (unsigned i = 0; i < box.corners.size(); ++i) {
        const auto& ray = box.corners[i];
        auto expected = signed_corner(minimum, i);
        for (double& value : expected)
            value *= ray.scale;
        if (!witness(m, cmd, p, up, required, ray.command, expected))
            return false;
    }
    return true;
}

std::optional<F11MomentReport> proposed(const F11Sense& m, const F11Flight& flight,
                                        const F11Action& action) noexcept
{
    if (!wing::valid_moment_floor(flight.moment_floor, flight.request.min_projected_support))
        return std::nullopt;
    if (action.wing.mode == OT_FALLBACK || flight.moment_floor.roll_nm == 0.)
        return F11MomentReport{};
    return assess_moments(m,
                          {flight.previous, flight.thrust_limits,
                           flight.request.min_projected_support, flight.moment_floor},
                          action.command);
}
} // namespace

std::optional<F11MomentReport> assess_moments(const F11Sense& m, const MomentContext& context,
                                              const F11Actuators& cmd) noexcept
{
    const auto& floor = context.floor;
    if (!wing::valid_projected_support(context.support_fraction) ||
        !wing::valid_moment_floor(floor, context.support_fraction))
        return std::nullopt;
    if (floor.roll_nm == 0.)
        return F11MomentReport{};
    if (!nominal(m) || !f11_bounds(&cmd))
        return std::nullopt;
    const auto up = minimum_projection(m, cmd);
    if (!up)
        return std::nullopt;

    // Rebuild from the last *issued* command, including power caps.
    // Neither the lagged readback nor the local proposal sets this box.
    F11Problem p{};
    populate_effectors(m, .5 * m.density * m.speed * m.speed * 14., p);
    const F11Flight flight{.previous = context.previous, .thrust_limits = context.limits};
    if (!f11_constrain(&m, &flight, &p))
        return std::nullopt;
    EffectorValues actual{};
    std::copy_n(cmd.thrust, F11_STATIONS, actual.begin());
    std::copy_n(cmd.surface, F11_SURFACES, actual.begin() + F11_STATIONS);
    if (!in_box(p, actual))
        return std::nullopt;

    const double required =
        std::max(0., context.support_fraction - m.wing_fraction) * m.mass * F11_G;
    const double protected_up = std::inner_product(up->begin(), up->end(), actual.begin(), 0.);
    if (protected_up + force_roundoff_n < required)
        return unavailable(F11_MOMENT_LOW_SUPPORT, required, protected_up, floor);
    const auto capacity = axis_reserve(p, actual, *up, required);
    if (!capacity)
        return unavailable(F11_MOMENT_UNVERIFIED, required, protected_up, floor);

    const MomentVector minimum{floor.roll_nm, floor.pitch_nm, floor.yaw_nm};
    F11MomentReport result{
        .status = F11_MOMENT_SOLVED, .required_up_n = required, .protected_up_n = protected_up};
    for (unsigned axis = 0; axis < 3u; ++axis) {
        const auto& neg = capacity->negative[axis];
        const auto& pos = capacity->positive[axis];
        const auto checked = [&](const AxisEndpoint& endpoint, double sign) {
            MomentVector expected{};
            expected[axis] = sign * endpoint.available_nm;
            return endpoint.available_nm >= 0. && endpoint.upper_nm >= endpoint.available_nm &&
                   std::isfinite(endpoint.upper_nm) &&
                   witness(m, cmd, p, *up, required, endpoint.command, expected);
        };
        if (!checked(neg, -1.) || !checked(pos, 1.))
            return unavailable(F11_MOMENT_UNVERIFIED, required, protected_up, floor);
        result.negative_nm[axis] = neg.available_nm;
        result.positive_nm[axis] = pos.available_nm;
        if (neg.available_nm < minimum[axis])
            result.negative_mask |= 1u << axis;
        if (pos.available_nm < minimum[axis])
            result.positive_mask |= 1u << axis;
    }
    if (floor.coupled) {
        const auto box = combined_moments(p, actual, *up, required, minimum);
        if (!box || !checked_box(m, cmd, p, *up, required, minimum, *box)) {
            // The six independent measurements are still meaningful.
            // None of them grants credit for a simultaneous correction.
            result.status = F11_MOMENT_BOX_UNVERIFIED;
            result.box = missing_box(floor);
        } else
            result.box = box->report;
    }
    return result;
}

bool same_moments(const F11MomentReport& a, const F11MomentReport& b) noexcept
{
    if (a.status != b.status || a.negative_mask != b.negative_mask ||
        a.positive_mask != b.positive_mask || a.required_up_n != b.required_up_n ||
        a.protected_up_n != b.protected_up_n || a.box.active != b.box.active ||
        a.box.short_corners != b.box.short_corners || a.box.minimum_scale != b.box.minimum_scale)
        return false;
    for (unsigned i = 0; i < 8u; ++i)
        if (a.box.scale[i] != b.box.scale[i])
            return false;
    for (unsigned axis = 0; axis < 3u; ++axis)
        if (a.negative_nm[axis] != b.negative_nm[axis] ||
            a.positive_nm[axis] != b.positive_nm[axis] ||
            a.box.floor_nm[axis] != b.box.floor_nm[axis])
            return false;
    return true;
}

bool evaluate_moments(const F11Sense& m, const F11Flight& flight, F11Action& action) noexcept
{
    const auto report = proposed(m, flight, action);
    if (!report)
        return false;
    action.moments = *report;
    return true;
}

bool review_moments(const F11Sense& m, const F11Flight& flight, const F11Action& action) noexcept
{
    const auto report = proposed(m, flight, action);
    if (!report || !same_moments(*report, action.moments) || action.moment_hold > 1u ||
        flight.defer_moments > action.moment_hold)
        return false;
    if (report->status == F11_MOMENT_OFF)
        return !action.moment_hold;
    const auto& wing = action.wing;
    const bool outbound =
        flight.request.intent == OT_CRUISE || flight.request.intent == OT_OUTBOUND;
    if (action.moment_hold && !outbound)
        return false;
    if (moment_short(*report) && outbound && !(wing.flags & OT_RETURN_LATCH) && !action.moment_hold)
        return false;
    if (action.moment_hold &&
        (wing.tilt_ceiling > flight.previous.tilt[0] || action.tilt_ref > flight.previous.tilt[0]))
        return false;
    return !moment_blocked(action) ||
           (!wing.reload.samples && !(wing.reload.flags & OT_RELOAD_RELEASE));
}

bool advances_transfer(const OtWing& before, const OtWingCommand& after, double previous_tilt_rad,
                       double issued_tilt_rad) noexcept
{
    return issued_tilt_rad > previous_tilt_rad ||
           (before.mode != OT_WING && after.mode == OT_WING) || after.blend > before.blend ||
           after.lateral_blend > before.lateral_blend || after.heading_blend > before.heading_blend;
}
} // namespace opentriplex
#endif
