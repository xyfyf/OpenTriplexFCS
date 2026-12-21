// SPDX-License-Identifier: GPL-3.0-or-later
#include "RecoveryController.hpp"
#include "vote11.h"
#include <algorithm>
#include <cassert>
#include <cmath>

using namespace opentriplex;

namespace
{
F11PilotInput cruise()
{
    F11PilotInput x{.frame = 53u, .valid = 7u};
    for (unsigned i = 0; i < 3; ++i) {
        x.sample_frame[i] = x.frame;
        auto& m = x.lane[i];
        m.density = 1.225;
        m.mass = 2400.;
        m.winding = .5;
        m.nav.q[0] = std::cos(.065);
        m.nav.q[2] = std::sin(.065);
        m.nav.p[2] = -12.;
        m.nav.v[0] = 60.;
        m.speed = 60. * std::cos(.13);
        m.wing_fraction = .98;
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            m.feedback.thrust[j] = 740.;
            m.feedback.tilt[j] = F11_HALF_PI;
        }
        m.feedback.surface[2] = m.feedback.surface[3] = .11;
    }
    return x;
}

void inject(F11PilotInput& x, bool jam, unsigned station)
{
    for (auto& m : x.lane) {
        if (jam) {
            m.jammed = 1u << station;
            m.feedback.tilt[station] -= .02;
        } else {
            m.unavailable = 1u << station;
            m.feedback.thrust[station] = 0.;
        }
    }
}

void event(bool jam, unsigned station)
{
    auto x = cruise();
    RecoveryController controller;
    RecoveryProposal result{};
    auto previous = x.lane[0].feedback;
    assert(controller.start(previous, x.frame));
    assert(!controller.start(previous, x.frame));
    inject(x, jam, station);
    if (!jam && (station == 0u || station == 3u)) {
        // Outer stations have four metres of yaw arm. This particular
        // cruise input cannot recover the demanded wrench in one tick.
        assert(controller.update(x, result) == RecoveryStatus::InsufficientAuthority);
        assert(!result.voters);
        auto m = x.lane[0];
        m.inhibit_unloading = true;
        F11Law law{};
        law.pitch_ref = .13;
        law.tilt_ref = F11_HALF_PI;
        F11Target target{};
        target.speed = 60.;
        target.altitude = 12.;
        F11Flight flight{.request = {.frame = x.frame, .intent = OT_INHIBIT, .path = {OT_LINE}},
                         .previous = m.feedback,
                         .bounded_recovery = 1u};
        F11Action trial{};
        assert(f11_fly(&law, &m, &target, &flight, &trial));
        assert(trial.limited && std::abs(trial.residual[3]) > 50.);
        return;
    }
    x.thrust_limits.active = 1u;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        x.thrust_limits.upper_n[j] = !jam && j == station ? 0. : 1050.;
    for (unsigned k = 0; k < 16; ++k) {
        assert(controller.update(x, result) == RecoveryStatus::Accepted);
        assert(result.voters == 7u && result.frame == x.frame && result.minimum_support >= .95);
        const auto& y = result.action;
        assert(!y.limited && y.wing.mode == OT_FALLBACK && (y.wing.flags & OT_NO_AUTHORITY));
        assert(f11_recheck(&x.lane[result.selected], &y));
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            assert(y.command.thrust[j] <= x.thrust_limits.upper_n[j]);
            if (!jam && j == station)
                assert(y.command.thrust[j] == 0.);
            else
                assert(std::abs(previous.thrust[j] - y.command.thrust[j]) <=
                       F11_THRUST_STEP_N + 1.e-9);
            const double expected = !jam ? F11_HALF_PI : j == station ? F11_HALF_PI - .02 :
                std::max(F11_HALF_PI - .02, previous.tilt[j] - .30 * F11_DT);
            assert(std::abs(y.command.tilt[j] - expected) < 1.e-12);
        }
        for (unsigned j = 0; j < F11_SURFACES; ++j)
            assert(std::abs(y.command.surface[j] - previous.surface[j]) <=
                   F11_SURFACE_STEP_RAD + 1.e-12);
        previous = y.command;
        ++x.frame;
        for (unsigned i = 0; i < 3; ++i) {
            x.lane[i].feedback = previous;
            x.sample_frame[i] = x.frame;
        }
    }
}

void fault_survey()
{
    auto x = cruise();
    const auto previous = x.lane[0].feedback;
    const auto before = survey_motor_losses(x, previous);
    assert(before && before->accepted_mask == 54u);
    assert(before->diagnostics[0].solved_lanes == 7u);
    assert((before->diagnostics[0].limited_axes & 8u) != 0u);
    assert(before->diagnostics[3].worst_abs_residual[3] > 50.);
    const auto trim = find_reserve_trim(x, previous);
    assert(trim && trim->survey.accepted_mask == 63u && trim->survey.peak_fraction < 1.);
    double total = 0.;
    for (double t : trim->reference.thrust)
        total += t;
    assert(std::abs(total - 4440.) < 1.e-8);
    assert(trim->reference.thrust[0] < previous.thrust[0]);
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        auto fault = x;
        for (auto& m : fault.lane)
            m.feedback = trim->reference;
        inject(fault, false, j);
        RecoveryController c;
        assert(c.start(trim->reference, fault.frame));
        for (unsigned k = 0; k < 16u; ++k) {
            RecoveryProposal proposal{};
            assert(c.update(fault, proposal) == RecoveryStatus::Accepted);
            assert(proposal.voters == 7u && proposal.motor_off == (1u << j));
            assert(proposal.action.command.thrust[j] == 0. && !proposal.action.limited);
            assert(f11_recheck(&fault.lane[0], &proposal.action));
            ++fault.frame;
            for (unsigned i = 0; i < 3; ++i) {
                fault.sample_frame[i] = fault.frame;
                fault.lane[i].feedback = proposal.action.command;
            }
        }
    }
    x.reused_feedback = 2u;
    assert(!survey_motor_losses(x, previous));
    x.reused_feedback = 0u;
    x.lane[1].feedback.tilt[1] -= .01;
    assert(!find_reserve_trim(x, previous));
    x = cruise();
    x.thrust_limits.active = 1u;
    for (double& cap : x.thrust_limits.upper_n)
        cap = 740.;
    assert(!find_reserve_trim(x, previous));
}

void rejection()
{
    auto x = cruise();
    RecoveryController c;
    RecoveryProposal out{.frame = 99u};
    const auto last = x.lane[0].feedback;
    assert(c.update(x, out) == RecoveryStatus::InvalidInput);
    assert(c.start(last, x.frame));
    assert(c.update(x, out) == RecoveryStatus::NoFaultPair);
    inject(x, false, 1u);
    const auto reject = [&](auto change, RecoveryStatus expected = RecoveryStatus::NoFaultPair) {
        auto bad = x;
        change(bad);
        const auto before = out;
        assert(c.update(bad, out) == expected);
        assert(out.frame == before.frame && out.voters == before.voters &&
               m11_commands_equal(&before.action.command, &out.action.command));
    };
    reject([](auto& b) { ++b.frame; }, RecoveryStatus::InvalidInput);
    reject([](auto& b) { b.reused_feedback = 3u; });
    reject([](auto& b) { --b.sample_frame[1]; --b.sample_frame[2]; });
    reject([](auto& b) { for (auto& m : b.lane) m.jammed = 4u; });
    reject([](auto& b) { for (auto& m : b.lane) m.feedback.thrust[1] = 100.; });
    reject([](auto& b) { for (auto& m : b.lane) m.speed -= 10.; });
    reject([](auto& b) { for (auto& m : b.lane) m.wing_fraction = .8; },
           RecoveryStatus::InsufficientAuthority);
    reject([](auto& b) {
        for (auto& m : b.lane) {
            m.speed = 28.;
            m.nav.v[0] = 28. / std::cos(.13);
        }
    }, RecoveryStatus::InsufficientAuthority);
    reject([](auto& b) { b.lane[0].nav.p[0] = 1.; b.lane[1].nav.p[0] = -1.; },
           RecoveryStatus::NoAgreement);
    x.lane[1].nav.omega[2] = .00001;
    x.lane[2].unavailable = 0u;
    assert(c.update(x, out) == RecoveryStatus::Accepted && out.voters == 3u);
    ++x.frame;
    for (auto& number : x.sample_frame)
        number = x.frame;
    reject([](auto& b) { for (auto& m : b.lane) m.mass += 1.; });
    reject([](auto& b) { inject(b, false, 2u); });
    reject([](auto& b) { b.lane[2] = b.lane[0]; b.valid = 6u; });
    assert(c.update(x, out) == RecoveryStatus::Accepted && out.frame == x.frame);
}
} // namespace

int main()
{
    rejection();
    fault_survey();
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        event(false, i);
        event(true, i);
    }
}
