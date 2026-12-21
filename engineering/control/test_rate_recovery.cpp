// SPDX-License-Identifier: GPL-3.0-or-later
#include "RateRecovery.hpp"
#include "tilt11.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
using namespace opentriplex;

F11Sense observe(const F11World& w, const F11Plant& plant)
{
    F11Loads loads{};
    assert(f11_loads(&plant, &w, &loads));
    F11Sense m{};
    m.feedback = plant.actual;
    m.mass = w.mass;
    m.density = w.rho;
    m.winding = w.winding;
    m.speed = std::sqrt(2. * loads.pressure / w.rho);
    m.wing_fraction = loads.lift / (w.mass * F11_G);
    m.unavailable = w.failed;
    std::copy_n(plant.body.p, 3, m.nav.p);
    std::copy_n(plant.body.q, 4, m.nav.q);
    std::copy_n(plant.body.v, 3, m.nav.v);
    std::copy_n(plant.body.omega, 3, m.nav.omega);
    return m;
}

void motor_loss(unsigned motor)
{
    F11World w{};
    f11_defaults(&w);
    F11Plant plant{};
    assert(f11_reset(&plant, &w));
    plant.body.q[0] = std::cos(.065);
    plant.body.q[2] = std::sin(.065);
    plant.body.v[0] = 60.;
    plant.body.p[2] = -12.;
    const double thrust[] = {439.1, 812.3, 944.1};
    for (unsigned j = 0; j < 6u; ++j) {
        plant.actual.thrust[j] = thrust[j % 3u];
        plant.actual.tilt[j] = F11_HALF_PI;
    }
    plant.actual.surface[2] = plant.actual.surface[3] = .18157;
    RateRecovery loop;
    assert(!loop.start(Configuration::TiltSix, plant.actual, 0, {10., 10., 50.}));
    assert(loop.start(Configuration::TiltSix, plant.actual, 0, {4800., 6200., 8700.}));
    double max_rate{}, max_position_error{}, max_thrust_error{};
    unsigned stable = 0u;
    for (unsigned k = 0; k < 120u; ++k) {
        // Failure starts with nonzero thrust. RK4, not predict(), feeds
        // the next measurement back into the triplex rate loop.
        if (k == 2u)
            w.failed = 1u << motor;
        const auto m = observe(w, plant);
        RateFrame x{.frame = k};
        for (auto& s : x.lane)
            s = {k, true, m, 4391., 0., {}};
        RecoveryPreview p{};
        if (k == 3u) {
            auto bad = x;
            bad.lane[0].target_rad_s[0] = NAN;
            bad.lane[1].fresh = false;
            assert(loop.step(bad, p) == PreviewStatus::NoPair && p.voters == 0u);
            assert(loop.rate_state()[0].frame == k - 1u);
        }
        const auto status = loop.step(x, p);
        assert(status == PreviewStatus::Transient || status == PreviewStatus::Settled);
        assert(p.voters == 7u);
        stable = status == PreviewStatus::Settled ? stable + 1u : 0u;
        if (w.failed)
            assert(p.trial.thrust[motor] == 0.);
        for (unsigned j = 0; j < 3u; ++j) {
            const auto& rate = loop.rate_state()[j];
            assert(rate.frame == k);
            assert(std::abs(rate.shortfall[1] - p.reviews[j].predicted_error.pitch_nm / 6200.) < 1.e-10);
        }
        assert(f11_integrate(&plant, &w, &p.trial, 8u));
        for (double omega : plant.body.omega)
            max_rate = std::max(max_rate, std::abs(omega));
        for (unsigned j = 0; j < 6u; ++j)
            max_thrust_error = std::max(max_thrust_error,
                                         std::abs(plant.actual.thrust[j] - p.predicted.thrust[j]));
        for (unsigned j = 0; j < 4u; ++j)
            max_position_error = std::max(max_position_error,
                                           std::abs(plant.actual.surface[j] - p.predicted.surface[j]));
    }
    std::printf("motor=%u last_settled_frames=%u peak_rate=%.6f lag_delta=%.3g N / %.3g rad\n",
                motor, stable, max_rate, max_thrust_error, max_position_error);
    assert(max_thrust_error < 1.e-5 && max_position_error < 1.e-6);
    assert(max_rate < .1 && stable >= 10u);
}
} // namespace

int main()
{
    for (unsigned motor = 0; motor < 6u; ++motor)
        motor_loss(motor);
}
