// SPDX-License-Identifier: GPL-3.0-or-later
// 表决后反馈 / Track the one issued vector on each supporter's own sample.
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "CommandFeedback.hpp"
#include "MomentGuard.hpp"
#include "RateFeedback.hpp"
#include "RateSchedule.hpp"
#include "VectorDirector.hpp"
#include "ClimbReview.hpp"
#include "WindVote.hpp"
#include "PilotCycle.hpp"
#include "tilt_internal.h"
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double reconstruction_tolerance = 1.e-5; // same as f11_recheck

bool over_limit(unsigned axis, double residual) noexcept
{
    return std::abs(residual) > (axis == 3u ? 50. : 150.);
}

// Relative reconstruction avoids changing the selected lane by even a
// rounding unit. A different tilt command does not change the measured
// nacelle geometry within the current sample.
std::optional<F11LaneFeedback> feedback_at(const F11Sense& sample, const F11Action& local,
                                           const F11Actuators& issued) noexcept
{
    const auto delta = effort_change(sample, local.command, issued);
    if (!delta)
        return std::nullopt;
    F11LaneFeedback r{};
    for (unsigned j = 0; j < 4; ++j) {
        r.demand[j] = local.demand[j];
        r.residual[j] = local.residual[j] - (*delta)[j];
        if (!(std::abs(r.demand[j]) <= 1.e6 && std::abs(r.residual[j]) <= 1.e6))
            return std::nullopt;
        if (over_limit(j, r.residual[j]))
            r.limited |= 1u << j;
    }
    return r;
}

} // namespace

bool track_recovery(const F11Sense& sample, const F11Action& local,
                    const F11Actuators& issued, F11Law& staged) noexcept
{
    const auto actual = issued_effort(sample, issued);
    if (!actual || local.moments.box.active)
        return false;
    for (unsigned i = 0; i < 4; ++i) {
        const double error = local.demand[i] - (*actual)[i];
        if (!std::isfinite(error) || over_limit(i, error))
            return false;
        staged.residual[i] = error;
    }
    F11RateBudget budget{};
    return close_rate_integral(staged.rate, staged.residual, local.moments, budget);
}

bool permits_handover(const F11Sense& sample, const F11Action& local,
                      const F11Actuators& command) noexcept
{
    const auto r = feedback_at(sample, local, command);
    return r && r->limited == 0u;
}

bool empty_feedback(const F11LaneFeedback& report) noexcept
{
    for (const double value : report.integral_rad_s2)
        if (value != 0.)
            return false;
    if (report.rate_schedule_flags || !same_rate_history(report.rate_history, {}))
        return false;
    for (unsigned j = 0; j < 4; ++j)
        if (report.demand[j] != 0. || report.residual[j] != 0.)
            return false;
    return !report.limited && !report.blocked_rate_axes && same_force_report(report.force, {}) &&
           !report.climb.active && report.climb.tas_rate_mps2 == 0. &&
           report.climb.ceiling_mps == 0. && same_moments(report.moments, {}) &&
           same_rate_budget(report.rate_budget, {}) && same_wind_witness(report.wind, {});
}

bool review_issued_feedback(const F11Sense& sample, const F11Actuators& command,
                            const F11Law& staged, const F11LaneFeedback& report) noexcept
{
    const auto actual = issued_effort(sample, command);
    if (!actual || report.blocked_rate_axes != staged.rate.blocked ||
        !same_rate_history(staged.rate_history, report.rate_history))
        return false;
    unsigned limited = 0u;
    for (unsigned j = 0; j < 4; ++j) {
        const double residual = report.residual[j];
        if (report.demand[j] != staged.last[j] || residual != staged.residual[j] ||
            !(std::abs(report.demand[j] - (*actual)[j] - residual) <= reconstruction_tolerance))
            return false;
        if (over_limit(j, residual))
            limited |= 1u << j;
    }
    auto check = staged.rate;
    F11RateBudget reapplied{};
    if (limited != report.limited ||
        !close_rate_integral(check, report.residual, report.moments, reapplied) ||
        !same_rate_budget(reapplied, report.rate_budget) ||
        check.blocked != report.blocked_rate_axes)
        return false;
    for (unsigned j = 0; j < 3; ++j)
        if (check.shortfall[j] != staged.rate.shortfall[j] ||
            check.integral[j] != staged.rate.integral[j] ||
            report.integral_rad_s2[j] != staged.rate.integral[j])
            return false;
    return true;
}

bool pilot::Cycle::track_issued()
{
    if (ballot.selected >= 3u || !pair(ballot.votes) || !(ballot.votes & (1u << ballot.selected)) ||
        (ballot.votes & ~computed) || (ballot.votes & quarantine))
        return false;
    const auto& issued = candidates[ballot.selected].action.command;
    feedback.tracking_mask = computed & ~quarantine;
    for (unsigned lane = 0; lane < 3; ++lane) {
        const unsigned bit = 1u << lane;
        if (!(feedback.tracking_mask & bit))
            continue;
        const auto& sample = input.lane[lane];
        const auto& local = candidates[lane].action;
        auto& launch = candidates[lane].target.launch;
        auto& control = next[lane].control;
        auto r = feedback_at(sample, local, issued);
        if (!r || control.rate.frame != baseline.next || control.wing.frame != baseline.next)
            return false;
        const auto moments = assess_moments(sample, candidates[lane].moment_context, issued);
        if (!moments || (lane == ballot.selected && !same_moments(*moments, local.moments)))
            return false;
        r->moments = *moments;
        const bool insufficient = r->limited || moment_short(*moments);
        const bool unsupported = !supports_moments(candidates[ballot.selected], candidates[lane]);
        // The third lane of overlapping pairs can return to a vote on
        // the very next sample. It may not keep an unsupported crossing.
        if (unsupported || (insufficient && ((local.wing.reload.flags & OT_RELOAD_RELEASE) ||
                                             (launch.flags & OT_LAUNCH_ACQUIRED)))) {
            if (ballot.votes & bit)
                return false;
            quarantine |= bit;
            feedback.tracking_mask &= ~bit;
            next[lane] = baseline.lane[lane];
            next[lane].healthy = 0u;
            continue;
        }
        if (!close_rate_integral(control.rate, r->residual, r->moments, r->rate_budget))
            return false;
        // Before the crossing, a peer's incompatible effort only cancels
        // THIS lane's accumulation. It does not veto normal track keeping.
        if (launch.stable_samples && insufficient) {
            launch.flags |= OT_LAUNCH_GUARD;
            launch.stable_samples = next[lane].route.launch.stable_samples = 0u;
        }
        if (local.wing.reload.samples && insufficient) {
            // Only the selected lane's report is published. Its own
            // allocation veto was already checked before the ballot.
            if (lane == ballot.selected)
                return false;
            control.wing.vertical = control.wing.release_deferred = 0u;
        }
        for (unsigned j = 0; j < 4; ++j)
            control.residual[j] = r->residual[j];
        if (control.force_trial.active &&
            !apply_force_feedback(control, sample, baseline.previous, input.thrust_limits, issued,
                                  r->force))
            return false;
        if (!review_force_feedback(control, sample, baseline.previous, input.thrust_limits, issued,
                                   baseline.plan.min_projected_support, r->force))
            return false;
        r->blocked_rate_axes = control.rate.blocked;
        for (unsigned i = 0; i < 3u; ++i)
            r->integral_rad_s2[i] = control.rate.integral[i];
        r->rate_history = control.rate_history;
        r->rate_schedule_flags = local.rates.schedule.flags;
        r->wind = wind_witness(local.wing, candidates[lane].target.acceleration);
        next[lane].wind = r->wind;
        r->climb = control.force_trial.climb;
        const auto& branch = candidates[ballot.selected].action.wing;
        const IssuedClimb climb{branch.climb_demand, branch.climb_feed_mps2,
                                bool(ballot.votes & bit)};
        if (!review_climb_vote(sample, control, baseline.previous, input.thrust_limits,
                               baseline.plan.min_projected_support, r->climb, climb))
            return false;
        if (!review_issued_feedback(sample, issued, control, *r))
            return false;
        feedback.lane[lane] = *r;
    }
    return true;
}
} // namespace opentriplex
#endif
