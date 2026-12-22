// SPDX-License-Identifier: GPL-3.0-or-later
#include "DynamicRecovery.hpp"
#include "FlightChecks.hpp"
#include "ResponseModel.hpp"
#include "ThrustBounds.hpp"
#include "vote11.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace opentriplex
{
namespace
{
bool faulty(const F11Sense& m) noexcept
{
    return m.unavailable || m.jammed || m.locked_surface;
}

bool admissible(Configuration type, const RecoverySample& sample) noexcept
{
    const auto& m = sample.sense;
    const auto& d = sample.demand;
    return pilot::usable_measurement(&m) && dynamic::axes_valid(type, m.feedback) &&
           !m.supply_lost && !m.retain && !m.synchronize && !m.inhibit_unloading &&
           !m.measured_vertical_load && m.unavailable < 64u && m.jammed < 64u &&
           m.locked_surface < 16u &&
           (type == Configuration::AssistedTilt ?
            (!m.jammed && !m.locked_surface && std::popcount(m.unavailable) <= 2 &&
             sample.assist_support >= 0. && sample.assist_support <= 7000./(m.mass*F11_G)) :
            (sample.assist_support == 0. && (type == Configuration::TiltSix || !m.jammed) &&
             std::popcount(m.unavailable)+std::popcount(m.jammed)+std::popcount(m.locked_surface) <= 1)) &&
           d.forward_n >= 0. && d.forward_n <= 42000. && d.up_n >= 0. && d.up_n <= 42000. &&
           std::abs(d.roll_nm) <= 1.e6 && std::abs(d.pitch_nm) <= 1.e6 &&
           std::abs(d.yaw_nm) <= 1.e6;
}

bool compatible(const F11Sense& a, const F11Sense& b) noexcept
{
    if (a.mass != b.mass || a.layout != b.layout || !std::equal(a.cg, a.cg + 3, b.cg))
        return false;
    if (a.unavailable != b.unavailable || a.jammed != b.jammed ||
        a.locked_surface != b.locked_surface)
        return false;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if ((a.jammed & (1u << j)) && std::abs(a.feedback.tilt[j] - b.feedback.tilt[j]) > .005)
            return false;
    for (unsigned j = 0; j < F11_SURFACES; ++j)
        if ((a.locked_surface & (1u << j)) &&
            std::abs(a.feedback.surface[j] - b.feedback.surface[j]) > .005)
            return false;
    return true;
}

struct Candidate {
    ResponseProblem problem{};
    F11Actuators command{};
    double error[5]{};
    double relief{}, braking{};
};

bool solve(Configuration type, const ActuatorResponse& response, const RecoverySample& sample,
           F11Actuators previous, const F11ThrustLimits& limits, PitchStrategy pitch,
           Candidate& result) noexcept
{
    const auto& m = sample.sense;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (m.unavailable & (1u << j))
            previous.thrust[j] = 0.;
    if (!valid_thrust_bounds(previous, limits))
        return false;

    // Change the command before prediction. The measured nacelles still
    // lag it, so the optimizer and independent review see the same axes.
    if (sample.return_tilt_rad) {
        const double angle = *sample.return_tilt_rad;
        if (!tilting(type) || m.jammed)
            return false;
        for (double& prior : previous.tilt) {
            if (!(angle >= 0. && angle <= prior && prior - angle <= .30 * F11_DT + 1.e-12))
                return false;
            prior = angle;
        }
    }
    auto lower = previous, upper = previous;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        lower.thrust[j] = std::max(0., previous.thrust[j] - F11_THRUST_STEP_N);
        upper.thrust[j] = (m.unavailable & (1u << j)) ? 0. : thrust_upper_bound(previous, limits, j);
    }
    for (unsigned j = 0; j < F11_SURFACES; ++j) {
        if (m.locked_surface & (1u << j))
            continue;
        lower.surface[j] = std::max(-.6, previous.surface[j] - F11_SURFACE_STEP_RAD);
        upper.surface[j] = std::min(.6, previous.surface[j] + F11_SURFACE_STEP_RAD);
    }
    const auto lo = response.predict(m, lower), hi = response.predict(m, upper);
    auto& p = result.problem;
    // Near horizontal, tiny pitch innovations otherwise drive opposite
    // motor slew stops. Penalize differential travel while the tail has
    // authority. Keep the original SI residual checks and hover scaling.
    if (sample.return_tilt_rad)
        p.thrust_scale_n = std::lerp(1800., 60., std::clamp((m.speed-12.)/18., 0., 1.));
    if (!lo || !hi || !dynamic::populate(type, m, sample.demand, *lo, p))
        return false;
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        const auto position = [j](const F11Actuators& a) {
            return j < F11_STATIONS ? a.thrust[j] : a.surface[j - F11_STATIONS];
        };
        p.lo[j] = position(*lo);
        p.hi[j] = position(*hi);
        p.preference[j] = position(m.feedback);
    }

    double solved[F11_EFFECTORS]{};
    unsigned iterations{};
    if (!allocate_response(p, solved, result.error, iterations))
        return false;
    result.relief = dynamic::relieve_pitch(p, solved, result.error);
    if (pitch == PitchStrategy::AnticipateTravel)
        result.braking = dynamic::brake_pitch(p, m, response.surface_tau, solved, result.error);

    // Recover an input inside the ORIGINAL command box. The forward
    // check below must reproduce every predicted physical residual.
    auto& command = result.command;
    command = previous;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double span = p.hi[j] - p.lo[j];
        const double share = span > 0. ? (solved[j] - p.lo[j]) / span : 0.;
        command.thrust[j] = std::lerp(lower.thrust[j], upper.thrust[j], share);
    }
    for (unsigned j = 0; j < F11_SURFACES; ++j)
        if (!(m.locked_surface & (1u << j)))
            command.surface[j] = dynamic::surface_command(m.feedback.surface[j], solved[6 + j],
                lower.surface[j], upper.surface[j], response.surface_tau);
    return dynamic::axes_valid(type, command);
}

std::array<double, 5> components(const Wrench& w) noexcept
{
    return {w.forward_n, w.up_n, w.roll_nm, w.pitch_nm, w.yaw_nm};
}

bool review(Configuration type, const ActuatorResponse& response, const RecoverySample& sample,
            const Candidate& local, RecoveryPreview& stage, unsigned i) noexcept
{
    const auto& m = sample.sense;
    const auto actual = response.predict(m, stage.trial);
    if (!actual)
        return false;
    auto& r = stage.reviews[i];
    r.measured_error = dynamic::residual(type, m, sample.demand, m.feedback);
    r.predicted_error = dynamic::residual(type, m, sample.demand, *actual);
    r.support_fraction = dynamic::support(m, *actual) + sample.assist_support;
    const auto before = components(r.measured_error), after = components(r.predicted_error);
    for (unsigned j = 0; j < 5u; ++j) {
        if (!std::isfinite(before[j]) || !std::isfinite(after[j]) ||
            (i == stage.selected && std::abs(after[j] - local.error[j]) > 1.e-6))
            return false;
        if (std::max(std::abs(before[j]), std::abs(after[j])) > (j == 4u ? 50. : 150.))
            r.short_axes |= 1u << j;
    }
    // Keep differential tail fixed. Only the smaller remaining travel
    // can be spent twice, once on each side, for additional pitch.
    const auto& p = local.problem;
    const double left = actual->surface[2], right = actual->surface[3];
    const double down = std::min(left - p.lo[8], right - p.lo[9]);
    const double up = std::min(p.hi[8] - left, p.hi[9] - right);
    if (down < -1.e-10 || up < -1.e-10 || !std::isfinite(r.support_fraction))
        return false;
    r.reserve = {2. * p.b[3][8] * std::max(0., down), 2. * p.b[3][8] * std::max(0., up)};
    if (i == stage.selected)
        stage.predicted = *actual;
    return true;
}
} // namespace

bool DynamicRecovery::start(Configuration type, const F11Actuators& previous,
                            uint32_t frame, ActuatorResponse response, PitchStrategy pitch) noexcept
{
    if (active_ || !dynamic::axes_valid(type, previous) || !response.valid() ||
        (pitch != PitchStrategy::Immediate && pitch != PitchStrategy::AnticipateTravel))
        return false;
    pitch_ = pitch;
    configuration_ = type;
    response_ = response;
    previous_ = previous;
    next_ = frame;
    active_ = true;
    return true;
}

PreviewStatus DynamicRecovery::step(const RecoveryFrame& x, RecoveryPreview& out) noexcept
{
    out = {};
    if (!active_ || x.frame != next_)
        return PreviewStatus::InvalidInput;
    unsigned eligible = 0u;
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& s = x.lane[i];
        if (!s.fresh || s.frame != next_ || !admissible(configuration_, s))
            continue;
        if (voters_) {
            if (!(voters_ & (1u << i)))
                continue;
            const bool cumulative = configuration_ == Configuration::AssistedTilt &&
                (s.sense.unavailable & reference_.unavailable) == reference_.unavailable;
            if (faulty(reference_) && !compatible(reference_, s.sense) && !cumulative)
                continue;
            if (reference_.mass != s.sense.mass || reference_.layout != s.sense.layout ||
                !std::equal(reference_.cg, reference_.cg + 3, s.sense.cg))
                continue;
        }
        eligible |= 1u << i;
    }
    unsigned group = 0u;
    for (unsigned i = 0; i < 3u; ++i)
        for (unsigned j = i + 1u; j < 3u; ++j) {
            const unsigned mask = (1u << i) | (1u << j);
            if ((eligible & mask) == mask && compatible(x.lane[i].sense, x.lane[j].sense))
                group |= mask;
        }
    if (std::popcount(group) < 2)
        return PreviewStatus::NoPair;

    Candidate candidates[3]{};
    M11Offer offers[3]{};
    unsigned solved{};
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& m = x.lane[i].sense;
        if (!(group & (1u << i)) || !solve(configuration_, response_, x.lane[i],
                                            previous_, x.limits, pitch_, candidates[i]))
            continue;
        offers[i] = {candidates[i].command, m.nav, m.density, m.speed};
        solved |= 1u << i;
    }
    if (std::popcount(solved) < 2)
        return PreviewStatus::Unverified;
    M11Ballot ballot{};
    if (!m11_pick(offers, solved, &ballot))
        return PreviewStatus::NoAgreement;

    const auto& winner = x.lane[ballot.selected].sense;
    RecoveryPreview stage{.frame = next_, .voters = ballot.votes, .selected = ballot.selected,
                          .pitch_relief_nm = candidates[ballot.selected].relief,
                          .pitch_braking_nm = candidates[ballot.selected].braking,
                          .trial = candidates[ballot.selected].command};
    bool within = true, insufficient = false;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(ballot.votes & (1u << i)))
            continue;
        if (!compatible(winner, x.lane[i].sense) ||
            !review(configuration_, response_, x.lane[i], candidates[i], stage, i))
            return PreviewStatus::Unverified;
        auto& r = stage.reviews[i];
        r.steady_support_ceiling = dynamic::steady_ceiling(x.lane[i].sense, stage.trial, x.limits)
                                   + x.lane[i].assist_support;
        insufficient = insufficient || r.steady_support_ceiling < .95;
        within = within && !r.short_axes && r.support_fraction >= .95;
    }

    const bool onset = faulty(winner) && (!faulty(reference_) ||
                       winner.unavailable != reference_.unavailable);
    if (!voters_ || onset)
        reference_ = winner;
    if (onset || voters_ != ballot.votes)
        consecutive_ = 0;
    consecutive_ = within && !insufficient ? std::min(3u, consecutive_ + 1u) : 0u;
    voters_ = ballot.votes;
    previous_ = stage.trial;
    stage.consecutive = consecutive_;
    out = stage;
    ++next_;
    if (insufficient)
        return PreviewStatus::SupportShortfall;
    return consecutive_ == 3u ? PreviewStatus::Settled : PreviewStatus::Transient;
}
} // namespace opentriplex
