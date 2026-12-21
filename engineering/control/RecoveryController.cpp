// SPDX-License-Identifier: GPL-3.0-or-later
#include "RecoveryController.hpp"
#include "CommandFeedback.hpp"
#include "FlightChecks.hpp"
#include "ThrustBounds.hpp"
#include "vote11.h"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool pair(unsigned mask) noexcept
{
    return mask == 3u || mask == 5u || mask == 6u || mask == 7u;
}

bool single_fault(const F11Sense& m) noexcept
{
    const unsigned fault = m.unavailable | m.jammed;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if ((m.unavailable & (1u << j)) && m.feedback.thrust[j] != 0.)
            return false;
    return fault && fault < 64u && !(fault & (fault - 1u)) && !(m.unavailable && m.jammed) &&
           !m.locked_surface && !m.supply_lost && !m.retain && !m.synchronize &&
           !m.inhibit_unloading && !m.measured_vertical_load && pilot::usable_measurement(&m);
}

double jam_angle(const F11Sense& m) noexcept
{
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (m.jammed & (1u << j))
            return m.feedback.tilt[j];
    return 0.;
}

// Use the less favorable vertical projection over each nacelle's travel.
// At the admitted attitudes the interior stationary point is a maximum.
double supported(const F11Sense& m, const F11Actuators& command) noexcept
{
    const auto& q = m.nav.q;
    const double up = 1. - 2. * (q[1] * q[1] + q[2] * q[2]);
    const double forward = 2. * (q[0] * q[2] - q[1] * q[3]);
    const auto projection = [&](double angle) {
        return up * std::cos(angle) + forward * std::sin(angle);
    };
    double force = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const double axis = std::min(projection(m.feedback.tilt[j]), projection(command.tilt[j]));
        force += std::min(command.thrust[j] * axis, m.feedback.thrust[j] * axis);
    }
    // Limit reported wing support by the lift available at this pressure.
    const double roll_sine = 2. * (q[0] * q[1] + q[2] * q[3]);
    const double bank_cos = up / std::hypot(up, roll_sine);
    const double capacity = .5 * m.density * m.speed * m.speed * wing::area *
                            wing::cl_limit * bank_cos / (m.mass * F11_G);
    return std::min(m.wing_fraction, capacity) + force / (m.mass * F11_G);
}

} // namespace

bool RecoveryController::start(const F11Actuators& last, uint32_t frame) noexcept
{
    if (active_ || !f11_bounds(&last))
        return false;
    for (double tilt : last.tilt)
        if (tilt != last.tilt[0])
            return false;
    last_ = last;
    next_ = frame;
    active_ = true;
    return true;
}

RecoveryStatus RecoveryController::update(const F11PilotInput& x, RecoveryProposal& out,
                                           RecoveryDiagnostics *diagnostics) noexcept
{
    if (diagnostics)
        *diagnostics = {};
    if (!active_ || x.frame != next_ || !pair(x.valid) || x.reused_feedback > 7u || x.brake ||
        x.envelope.active || !wing::valid_envelope(x.envelope) ||
        x.rotor.stage != F11_ROUTE_REFERENCE || x.rotor.evidence ||
        x.rotor.height_m != 0. || x.rotor.climb_mps != 0. || x.rotor.acceleration_mps2 != 0.)
        return RecoveryStatus::InvalidInput;
    const unsigned eligible = (voters_ ? voters_ : 7u) & x.valid & ~x.reused_feedback;
    unsigned group = 0u, available = 0u;
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& m = x.lane[i];
        if (!(eligible & (1u << i)) || x.sample_frame[i] != next_ || !single_fault(m) ||
            (voters_ && (m.unavailable != motor_ || m.jammed != jam_ || m.mass != mass_ ||
                         m.layout != layout_ || !std::equal(m.cg, m.cg + 3, cg_) ||
                         std::abs(jam_angle(m) - jam_angle_) > .005)))
            continue;
        available |= 1u << i;
    }
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(available & (1u << i)))
            continue;
        const auto& m = x.lane[i];
        for (unsigned j = i + 1u; j < 3u; ++j) {
            const auto& other = x.lane[j];
            if ((available & (1u << j)) &&
                other.unavailable == m.unavailable && other.jammed == m.jammed &&
                other.mass == m.mass && other.layout == m.layout &&
                std::equal(m.cg, m.cg + 3, other.cg))
                group |= (1u << i) | (1u << j);
        }
    }
    if (!pair(group))
        return RecoveryStatus::NoFaultPair;

    // The off station has no remaining travel. A zero power ceiling for
    // that station must not invalidate the slew box of the five survivors.
    auto previous = last_;
    const auto& agreed = x.lane[(group & 1u) ? 0u : 1u];
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (agreed.unavailable & (1u << j))
            previous.thrust[j] = 0.;
    if (!valid_thrust_bounds(previous, x.thrust_limits))
        return RecoveryStatus::InvalidInput;

    F11Law staged[3]{};
    F11Action actions[3]{};
    F11Target targets[3]{};
    M11Offer offers[3]{};
    unsigned solved = 0u;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(group & (1u << i)))
            continue;
        auto m = x.lane[i];
        m.synchronize = m.jammed != 0u;
        m.inhibit_unloading = true;
        auto& law = staged[i];
        law = control_[i];
        auto& target = targets[i];
        target = hold_[i];
        if (!voters_) {
            const auto& q = m.nav.q;
            law.pitch_ref = std::asin(std::clamp(2. * (q[0] * q[2] - q[1] * q[3]), -1., 1.));
            law.tilt_ref = last_.tilt[0];
            target.speed = std::hypot(m.nav.v[0], m.nav.v[1]);
            target.altitude = -m.nav.p[2];
            target.course = target.speed > 5. ? std::atan2(m.nav.v[1], m.nav.v[0])
                                               : std::atan2(2. * (q[0] * q[3] + q[1] * q[2]),
                                                            1. - 2. * (q[2] * q[2] + q[3] * q[3]));
            target.path_n = m.nav.p[0];
            target.path_e = m.nav.p[1];
        }
        F11Flight flight{.request = {.frame = next_,
                                      .intent = OT_INHIBIT,
                                      .path = {OT_LINE, target.path_n, target.path_e, target.course}},
                         .previous = previous,
                         .thrust_limits = x.thrust_limits,
                         .bounded_recovery = 1u};
        if (!f11_fly(&law, &m, &target, &flight, &actions[i]) ||
            actions[i].wing.mode != OT_FALLBACK)
            continue;
        if (diagnostics) {
            diagnostics->solved_lanes |= 1u << i;
            std::copy_n(actions[i].demand, 4, diagnostics->demand[i].begin());
            diagnostics->limited_axes |= actions[i].limited;
            auto& worst = diagnostics->worst_abs_residual;
            for (unsigned j = 0; j < 4u; ++j)
                worst[j] = std::max(worst[j], std::abs(actions[i].residual[j]));
        }
        if (actions[i].limited)
            continue;
        offers[i] = {actions[i].command, m.nav, m.density, m.speed};
        solved |= 1u << i;
    }
    if (!pair(solved))
        return RecoveryStatus::InsufficientAuthority;
    M11Ballot ballot{};
    if (!m11_pick(offers, solved, &ballot))
        return RecoveryStatus::NoAgreement;
    const auto& chosen = actions[ballot.selected];
    const auto& winner = x.lane[ballot.selected];
    double floor = 10., peak = 0.;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(ballot.votes & (1u << i)))
            continue;
        const double support = supported(x.lane[i], chosen.command);
        if (!(support >= .95) || std::abs(jam_angle(x.lane[i]) - jam_angle(winner)) > .005 ||
            !track_recovery(x.lane[i], actions[i], chosen.command, staged[i]))
            return RecoveryStatus::InsufficientAuthority;
        floor = std::min(floor, support);
        for (unsigned j = 0; j < 4u; ++j)
            peak = std::max(peak, std::abs(staged[i].residual[j]) / (j == 3u ? 50. : 150.));
    }
    for (unsigned i = 0; i < 3u; ++i) {
        control_[i] = staged[i];
        hold_[i] = targets[i];
    }
    if (!voters_) {
        mass_ = winner.mass;
        layout_ = winner.layout;
        std::copy_n(winner.cg, 3, cg_);
        jam_angle_ = jam_angle(winner);
        motor_ = winner.unavailable;
        jam_ = winner.jammed;
    }
    voters_ = ballot.votes;
    last_ = chosen.command;
    out = {next_, voters_, ballot.selected, motor_, jam_, chosen, floor, peak};
    ++next_;
    return RecoveryStatus::Accepted;
}
} // namespace opentriplex
