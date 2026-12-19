// SPDX-License-Identifier: GPL-3.0-or-later
// 独立核算表决后的积分反馈 / Single-frame vote and PID checks.
#include "CommandFeedback.hpp"
#include "vote11.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>

namespace
{
using namespace opentriplex;
struct Frame {
    F11Pilot pilot{};
    F11PilotInput in{.frame = 83u, .sample_frame = {83u, 83u, 83u}, .valid = 7u};
    F11PilotOutput out{};

    Frame()
    {
        constexpr OtRoute route{.fix = {{0., 0., 12., 0.}, {4200., 0., 12., 0.}},
                                .count = 2,
                                .entry = OT_FROM_HOVER,
                                .speed = 60.};
        for (auto& sample : in.lane) {
            sample.nav.q[0] = 1.;
            sample.nav.p[2] = -12.;
            sample.mass = 2400.;
            sample.density = 1.225;
            sample.winding = .5;
            for (double& thrust : sample.feedback.thrust)
                thrust = sample.mass * F11_G / 6.;
        }
        assert(f11_pilot_init(&pilot, &route, &in.lane[0].feedback, in.frame) == OT_PLAN_OK);
    }

    void accept()
    {
        assert(f11_pilot_step(&pilot, &in, &out) == F11_PILOT_OK);
        assert(out.votes == pilot.last_votes && out.selected == pilot.last_selected);
        assert(out.feedback.tracking_mask == (7u ^ out.quarantine));
        assert(m11_commands_equal(&out.action.command, &pilot.previous));
    }
};

// Vertical rotors, zero dynamic pressure. This reference calculation
// does not use the allocator, its matrix, or the recheck implementation.
ControlEffort hover_effort(const F11Actuators& command)
{
    const auto& t = command.thrust;
    return {t[0] + t[1] + t[2] + t[3] + t[4] + t[5],
            4. * (t[0] - t[3]) + 1.7 * (t[1] - t[4]) + 1.1 * (t[2] - t[5]),
            .7 * (t[0] + t[1] + t[3] + t[4]) - 1.4 * (t[2] + t[5]),
            .08 * (t[0] - t[1] + t[2] - t[3] + t[4] - t[5])};
}

void each_lane_tracks_the_winner()
{
    for (unsigned middle = 0; middle < 3; ++middle) {
        Frame f;
        f.in.lane[(middle + 1u) % 3u].nav.omega[0] = .005;
        f.in.lane[(middle + 2u) % 3u].nav.omega[0] = -.005;
        f.accept();
        assert(f.out.votes == 7u && f.out.selected == middle);
        const auto issued = hover_effort(f.out.action.command);
        for (unsigned i = 0; i < 3; ++i) {
            const auto& staged = f.pilot.lane[i].control;
            const auto& report = f.out.feedback.lane[i];
            const auto& rate = staged.rate;
            assert(review_issued_feedback(f.in.lane[i], f.pilot.previous, staged, report));
            for (unsigned j = 0; j < 4; ++j) {
                assert(std::abs(report.demand[j] - issued[j] - report.residual[j]) < 1.e-7);
                assert(staged.residual[j] == report.residual[j]);
                if (i == middle)
                    assert(f.out.action.residual[j] == report.residual[j]);
            }
            assert(rate.shortfall[0] == report.residual[1] / 4800.);
            assert(rate.shortfall[1] == report.residual[2] / 6200.);
            assert(rate.shortfall[2] == report.residual[3] / 8700.);
            assert(staged.steps == 1u && rate.frame == f.in.frame);
            if (i == middle) {
                assert(report.limited == f.out.action.limited);
                continue;
            }
            const double error = -f.in.lane[i].nav.omega[0];
            const double free = 3.2 * F11_DT * error * (1. - error * error / (.6 * .6));
            assert(std::abs(free - rate.free_i[0]) < 1.e-15);
            assert(std::abs(report.residual[1]) > 150. && (report.limited & 2u));
            assert((report.blocked_rate_axes & 1u) && rate.integral[0] == 0.);
            assert(rate.free_i[0] * report.residual[1] > 0.);
        }
    }
}

void integrity()
{
    Frame f;
    f.in.lane[1].nav.omega[0] = .005;
    f.accept();
    const auto& result = f.out.feedback.lane[1];
    const auto& staged = f.pilot.lane[1].control;
    const auto verified = [&](const F11Law& state, const F11LaneFeedback& data) {
        return review_issued_feedback(f.in.lane[1], f.pilot.previous, state, data);
    };
    assert(verified(staged, result));
    for (unsigned i = 0; i < 4; ++i) {
        auto forged = result;
        forged.demand[i] += .02;
        assert(!verified(staged, forged));
        forged = result;
        forged.residual[i] += .02;
        assert(!verified(staged, forged));
        auto damaged = staged;
        damaged.residual[i] = forged.residual[i];
        assert(!verified(damaged, forged)); // report and state agree, physics do not
        if (i == 3u)
            continue;
        damaged = staged;
        damaged.rate.integral[i] += .001;
        assert(!verified(damaged, result));
        damaged = staged;
        damaged.rate.shortfall[i] -= .001;
        assert(!verified(damaged, result));
    }
    auto forged = result;
    forged.limited ^= 4u;
    assert(!verified(staged, forged));
    forged = result;
    forged.blocked_rate_axes ^= 1u;
    assert(!verified(staged, forged));
    auto measurement = f.in.lane[1];
    measurement.nav.q[0] = std::numeric_limits<double>::quiet_NaN();
    assert(!issued_effort(measurement, f.pilot.previous));
    auto altered = f.pilot.previous;
    altered.thrust[2] -= 200.;
    assert(!permits_handover(f.in.lane[f.out.selected], f.out.action, altered));
    assert(permits_handover(f.in.lane[f.out.selected], f.out.action, f.pilot.previous));
    altered.thrust[0] = -1.;
    assert(!effort_change(f.in.lane[0], f.pilot.previous, altered));
}

void voting_masks()
{
    for (const unsigned mask : {3u, 5u, 6u}) {
        Frame f;
        f.in.valid = mask;
        f.in.lane[1].nav.omega[0] = .005;
        f.accept();
        assert(f.out.votes == mask && f.out.feedback.tracking_mask == mask);
        for (unsigned i = 0; i < 3u; ++i)
            assert(empty_feedback(f.out.feedback.lane[i]) == !(mask & (1u << i)));
    }
    Frame f;
    f.in.lane[0].nav.p[0] = -.3;
    f.in.lane[2].nav.p[0] = .3;
    f.in.lane[2].nav.omega[0] = .002;
    f.accept();
    assert(f.out.selected == 1u && f.out.votes == 3u && !f.out.quarantine);
    assert(f.out.feedback.tracking_mask == 7u);
    const auto& third = f.out.feedback.lane[2];
    assert(std::abs(third.residual[1] + 96.) < .01);
    assert(third.residual[1] == f.pilot.lane[2].control.residual[1]);
    assert(third.blocked_rate_axes & 1u);

    // A rejected replacement may not consume the previous feedback.
    F11Pilot held;
    F11PilotOutput previous;
    std::memcpy(&held, &f.pilot, sizeof held);
    std::memcpy(&previous, &f.out, sizeof previous);
    ++f.in.frame;
    for (auto& s : f.in.sample_frame)
        s = f.in.frame;
    f.in.lane[0].nav.p[0] = -1.;
    f.in.lane[2].nav.p[0] = 1.;
    assert(f11_pilot_step(&f.pilot, &f.in, &f.out) == F11_PILOT_CONSENSUS);
    assert(!std::memcmp(&held, &f.pilot, sizeof held));
    assert(!std::memcmp(&previous, &f.out, sizeof previous));
}
} // namespace

int main()
{
    each_lane_tracks_the_winner();
    integrity();
    voting_masks();
}
