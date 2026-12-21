// SPDX-License-Identifier: GPL-3.0-or-later
#include "FaultIsolation.hpp"
#include "FlightCodec.hpp"
#include "RateRecovery.hpp"
#include "LiftCruisePlant.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
using namespace opentriplex;

SensorFrame observe(const F11Plant& p, unsigned k)
{
    SensorFrame x{.number = k, .release_us = 5000u * k};
    for (auto& s : x.lanes) {
        s.qualified = true;
        s.frame = k;
        s.readback_time_us = x.release_us;
        s.measured = codec::unpack(p.actual);
    }
    return x;
}

void jam(unsigned axis)
{
    F11World w{};
    F11Plant p{};
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    FaultIsolation detector;
    assert(detector.start(0, 0));
    auto cmd = p.actual;
    if (axis < 6u)
        w.jammed = 1u << axis;
    else
        w.stuck_surface = 1u << (axis - 6u);
    unsigned detected{};
    for (unsigned k = 0; k < 24u; ++k) {
        const auto evidence = detector.inspect(observe(p, k), codec::unpack(cmd));
        if (k <= 8u)
            assert(evidence.state == IsolationState::Monitoring);
        if (evidence.state == IsolationState::Confirmed && !detected)
            detected = k;
        if (k >= 19u || detected) {
            assert(evidence.state == IsolationState::Confirmed && evidence.voters == 7u);
            assert(evidence.tilt_jam == w.jammed && evidence.surface_lock == w.stuck_surface);
        }
        // A jam at rest produces no residual. Excite all axes after 40 ms.
        if (k >= 8u) {
            for (double& value : cmd.tilt)
                value += .0015;
            for (double& value : cmd.surface)
                value += .003;
        }
        assert(f11_integrate(&p, &w, &cmd, 4u));
    }
    assert(detected == (axis < 6u ? 18u : 12u));
    std::printf("jam_axis=%u detection_after_excitation_ms=%u\n", axis, (detected - 8u) * 5u);
}

void lift_loss(unsigned motor)
{
    F11World w{};
    F11Plant p{};
    f11_defaults(&w);
    assert(f11_reset(&p, &w));
    p.body.p[2] = -45.;
    p.actual = {};
    for (unsigned j = 0; j < 4; ++j)
        p.actual.thrust[j] = w.mass * F11_G / 4.;
    p.actual.tilt[4] = p.actual.tilt[5] = F11_HALF_PI;
    auto last = p.actual;
    FaultIsolation detector;
    RateRecovery controller;
    assert(detector.start(0, 0));
    assert(controller.start(Configuration::LiftFourCruiseTwo, last, 0, {4800., 6200., 8700.}));
    unsigned detected{}, shorts{};
    double upper{};
    for (unsigned k = 0; k < 100u; ++k) {
        if (k == 10u)
            w.failed = 1u << motor;
        const auto x = observe(p, k);
        const auto f = detector.inspect(x, codec::unpack(last));
        assert(f.state != IsolationState::Invalid && f.state != IsolationState::Ambiguous);
        if (f.state == IsolationState::Confirmed) {
            assert(f.motor_off == w.failed);
            if (!detected)
                detected = k;
        }
        RateFrame requested{.frame = k};
        for (auto& lane : requested.lane) {
            lane.frame = k;
            lane.fresh = true;
            lane.up_n = w.mass * F11_G;
            auto& m = lane.sense;
            m.feedback = p.actual;
            m.mass = w.mass;
            m.density = w.rho;
            m.unavailable = f.motor_off;
            const auto& q = p.body.q;
            const auto& v = p.body.v;
            m.speed = std::max(0., (1. - 2. * (q[2]*q[2] + q[3]*q[3])) * v[0] +
                2. * (q[1]*q[2] + q[0]*q[3]) * v[1] + 2. * (q[1]*q[3] - q[0]*q[2]) * v[2]);
            std::copy_n(q, 4, m.nav.q);
            std::copy_n(v, 3, m.nav.v);
            std::copy_n(p.body.p, 3, m.nav.p);
            std::copy_n(p.body.omega, 3, m.nav.omega);
        }
        RecoveryPreview result{};
        const auto status = controller.step(requested, result);
        assert(result.voters == 7u);
        if (k == 9u)
            assert(status == PreviewStatus::Settled);
        if (detected) {
            assert(status == PreviewStatus::SupportShortfall);
            upper = std::max(upper, result.reviews[result.selected].steady_support_ceiling);
            ++shorts;
        }
        // Deliberately continue this adverse experiment after the alert
        // to measure lost height. No publication or landing claim.
        last = result.trial;
        assert(lift_cruise_step(p, w, last, 4u));
    }
    std::printf("lift_loss=%u detect_ms=%u insufficient_frames=%u ceiling=%.4f drop=%.4f m\n",
                motor, (detected - 10u) * 5u, shorts, upper, p.body.p[2] + 45.);
    assert(detected == 13u && shorts == 87u && upper < .95 && p.body.p[2] > -44.95);
}
} // namespace

int main()
{
    for (unsigned j = 0; j < 10u; ++j)
        jam(j);
    for (unsigned j = 0; j < 4u; ++j)
        lift_loss(j);
}
