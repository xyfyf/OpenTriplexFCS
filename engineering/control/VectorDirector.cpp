// SPDX-License-Identifier: GPL-3.0-or-later
#include "VectorDirector.hpp"
#include "TiltReach.hpp"
#include "ThrustBounds.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
StationValues stations(const double (&v)[F11_STATIONS]) noexcept
{
    StationValues result{};
    std::copy_n(v, F11_STATIONS, result.begin());
    return result;
}

Actuators actuators(const F11Actuators& x) noexcept
{
    Actuators result{.thrust_newtons = stations(x.thrust), .tilt_radians = stations(x.tilt)};
    std::copy_n(x.surface, F11_SURFACES, result.surface_radians.begin());
    return result;
}

Attitude attitude(const F11Sense& m) noexcept
{
    const auto& q = m.nav.q;
    return {q[0], q[1], q[2], q[3]};
}

std::optional<ThrustLimits> ceilings(const F11Flight& flight) noexcept
{
    if (!flight.thrust_limits.active)
        return std::nullopt;
    return ThrustLimits{stations(flight.thrust_limits.upper_n)};
}

std::optional<OtVectorReport> evaluate(const F11Sense& m, const F11Flight& flight,
                                       const F11Action& action, double proposed) noexcept
{
    return assess_vector({.attitude = attitude(m),
                          .measured = actuators(m.feedback),
                          .previous = actuators(flight.previous),
                          .allocated_thrust_n = stations(action.command.thrust),
                          .limits = ceilings(flight),
                          .course_rad = action.wing.track.course,
                          .mass_kg = m.mass,
                          .wing_fraction = m.wing_fraction,
                          .floor_fraction = flight.request.min_projected_support,
                          .proposed_tilt_rad = proposed});
}
} // namespace

std::optional<VectorCollective> prepare_vector_collective(const F11Sense& m,
                                                          const F11Flight& flight, double course,
                                                          double up_mps2, double along_n,
                                                          F11ForceTrial *trial) noexcept
{
    const double minimum = flight.request.min_projected_support;
    if (!wing::ok(minimum, .90, 1.) || !wing::bounded(up_mps2, 2.))
        return std::nullopt;
    // The local up axis already includes bank and pitch. A second
    // division by cos(bank) would charge the same lift loss twice.
    const double lift = m.wing_fraction * m.mass * F11_G;
    const CollectiveRequest demand{.attitude = attitude(m),
                                   .measured_tilt_rad = stations(m.feedback.tilt),
                                   .measured_thrust_n = stations(m.feedback.thrust),
                                   .previous_thrust_n = stations(flight.previous.thrust),
                                   .limits = ceilings(flight),
                                   .course_rad = course,
                                   .up_n = m.mass * (F11_G + up_mps2) - lift,
                                   .along_n = along_n,
                                   .minimum_up_n =
                                       std::max(0., minimum - m.wing_fraction) * m.mass * F11_G};
    const auto answer = vector_collective(demand);
    if (answer && trial) {
        trial->frame = flight.request.frame;
        trial->course_rad = course;
        trial->along_n = demand.along_n;
        trial->up_n = demand.up_n;
        trial->minimum_up_n = demand.minimum_up_n;
    }
    return answer;
}

namespace
{
std::optional<ForceDecision> issued_projection(const F11Law& state, const F11Sense& sample,
                                               const F11Actuators& previous,
                                               const F11ThrustLimits& limits,
                                               const F11Actuators& issued) noexcept
{
    if (state.force_trial.frame != state.wing.frame || !valid_thrust_bounds(previous, limits))
        return std::nullopt;
    ForceObservation input{.attitude = attitude(sample),
                           .measured_tilt_rad = stations(sample.feedback.tilt),
                           .previous_n = stations(previous.thrust),
                           .issued_n = stations(issued.thrust),
                           .pitch_shortfall_nm = state.residual[2]};
    if (limits.active)
        input.limits = ThrustLimits{stations(limits.upper_n)};
    return force_feedback(state.force_trial, input);
}
} // namespace

bool apply_force_feedback(F11Law& state, const F11Sense& sample, const F11Actuators& previous,
                          const F11ThrustLimits& limits, const F11Actuators& issued,
                          OtForceReport& report) noexcept
{
    const auto outcome = issued_projection(state, sample, previous, limits, issued);
    if (!outcome)
        return false;
    const auto& value = outcome->accepted;
    state.speed_i = value.speed_mps2;
    state.height_i = value.height_mps2;
    state.wing.power_i = value.power_w_kg;
    state.wing.balance_i = value.balance_mps;
    report = outcome->report;
    return true;
}

bool review_force_feedback(const F11Law& state, const F11Sense& sample,
                           const F11Actuators& previous, const F11ThrustLimits& limits,
                           const F11Actuators& issued, double floor_fraction,
                           const OtForceReport& report) noexcept
{
    if (floor_fraction == 0.)
        return !state.force_trial.active && same_force_report(report, {});
    if (!wing::ok(floor_fraction, .90, 1.) || !wing::ok(sample.wing_fraction, -1., 2.) ||
        !wing::ok(sample.mass, 1600., 3000.) ||
        report.minimum_up_n !=
            std::max(0., floor_fraction - sample.wing_fraction) * sample.mass * F11_G)
        return false;
    const auto check = issued_projection(state, sample, previous, limits, issued);
    if (!check || !same_force_report(check->report, report))
        return false;
    const auto& expected = check->accepted;
    return state.speed_i == expected.speed_mps2 && state.height_i == expected.height_mps2 &&
           state.wing.power_i == expected.power_w_kg &&
           state.wing.balance_i == expected.balance_mps;
}

bool schedule_allocated_tilt(const F11Sense& m, const F11Flight& flight, F11Action& action) noexcept
{
    if (flight.request.min_projected_support == 0. || action.wing.mode == OT_FALLBACK)
        return true;
    const auto report = evaluate(m, flight, action, action.tilt_ref);
    if (!report)
        return false;
    action.thrust_vector = *report;
    if (vector_limited(*report))
        action.wing.flags |= OT_VECTOR_LIMIT;
    if (report->flags & OT_VECTOR_HELD) {
        action.tilt_ref = report->allowed_tilt_rad;
        action.wing.tilt_ceiling = std::min(action.wing.tilt_ceiling, action.tilt_ref);
        for (double& angle : action.command.tilt)
            angle = action.tilt_ref;
    }
    return true;
}

bool review_allocated_tilt(const F11Sense& m, const F11Flight& flight,
                           const F11Action& action) noexcept
{
    const auto& r = action.thrust_vector;
    const bool limited = action.wing.flags & OT_VECTOR_LIMIT;
    if (flight.request.min_projected_support == 0. || action.wing.mode == OT_FALLBACK)
        return !limited && same_vector_report(r, {});
    const OtTrackSample ground{.north = m.nav.p[0],
                               .east = m.nav.p[1],
                               .vn = m.nav.v[0],
                               .ve = m.nav.v[1],
                               .lateral_budget = 1.4};
    OtTrack path{};
    if (!ot_track(&flight.request.path, &ground, &path) || path.course != r.course_rad)
        return false;
    const auto rebuilt = evaluate(m, flight, action, r.proposed_tilt_rad);
    if (!rebuilt || !same_vector_report(r, *rebuilt) || limited != vector_limited(r) ||
        r.allowed_tilt_rad != action.tilt_ref ||
        std::abs(r.proposed_tilt_rad - r.previous_tilt_rad) >
            action.wing.tilt_rate * F11_DT + 1.e-12)
        return false;
    if ((r.flags & OT_VECTOR_HELD) && action.wing.tilt_ceiling > r.allowed_tilt_rad)
        return false;
    const bool inbound = action.wing.mode == OT_RELOAD || action.wing.mode == OT_DECELERATE ||
                         (action.wing.reload.flags & OT_RELOAD_RELEASE);
    return !inbound || r.proposed_tilt_rad <= r.previous_tilt_rad;
}

bool supports_vector(const F11Sense& m, const OtVectorReport& own,
                     const F11Actuators& proposal) noexcept
{
    if (!own.flags)
        return true;
    const double angle = proposal.tilt[0];
    if (!(own.flags & OT_VECTOR_ACTIVE) || !f11_bounds(&proposal))
        return false;
    for (double value : proposal.tilt)
        if (value != angle)
            return false;
    if ((own.flags & OT_VECTOR_HELD) && angle > own.allowed_tilt_rad)
        return false;
    // A return never moves further forward. A peer in the same state
    // must still be free to reload a rotor that is short of support.
    if ((own.flags & OT_VECTOR_BACK) && angle > own.previous_tilt_rad)
        return false;
    const auto point = solve_tilt_reach(attitude(m), stations(m.feedback.tilt),
                                        stations(proposal.thrust), angle, angle, own.required_up_n);
    if (!point)
        return false;
    // If no solution exists, another complete candidate may improve
    // the deficit but may not worsen it on this lane's measurement.
    const double minimum = std::min(own.required_up_n, own.allowed_up_n);
    return point->allowed_up_n + 1.e-8 >= minimum;
}
} // namespace opentriplex
