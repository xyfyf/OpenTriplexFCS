// SPDX-License-Identifier: GPL-3.0-or-later
#include "DynamicRecovery.hpp"
#include <cassert>
#include <cmath>

namespace
{
using namespace opentriplex;
RecoveryFrame cruise()
{
    RecoveryFrame f{};
    for (auto& s : f.lane) {
        s.fresh = true;
        auto& m = s.sense;
        m.mass = 2400.;
        m.density = 1.225;
        m.nav.q[0] = 1.;
        m.nav.v[0] = m.speed = 60.;
        m.wing_fraction = .98;
        for (unsigned i = 0; i < 6; ++i) {
            m.feedback.thrust[i] = 740.;
            m.feedback.tilt[i] = F11_HALF_PI;
        }
        s.demand.forward_n = 4440.;
    }
    return f;
}

void advance(RecoveryFrame& f, const RecoveryPreview& p)
{
    ++f.frame;
    for (auto& s : f.lane) {
        s.frame = f.frame;
        s.sense.feedback = p.predicted;
    }
}

void voting()
{
    auto f = cruise();
    DynamicRecovery run;
    RecoveryPreview p{};
    assert(run.start(Configuration::TiltSix, f.lane[0].sense.feedback, 0));
    assert(!run.start(Configuration::TiltSix, {}, 0));
    for (unsigned k = 0; k < 3; ++k) {
        const auto status = run.step(f, p);
        assert(status == (k == 2 ? PreviewStatus::Settled : PreviewStatus::Transient));
        assert(p.consecutive == k + 1 && p.voters == 7u);
        advance(f, p);
    }
    f.lane[0].sense.unavailable = 1u;
    f.lane[1].sense.unavailable = 2u;
    f.lane[2].fresh = false;
    assert(run.step(f, p) == PreviewStatus::NoPair && !p.voters);
    f.lane[1].sense.unavailable = 1u;
    f.lane[1].sense.nav.p[0] = 2.;
    assert(run.step(f, p) == PreviewStatus::NoAgreement);
    f.lane[1].sense.nav.p[0] = 0.;
    assert(run.step(f, p) == PreviewStatus::Transient && p.voters == 3u);
    assert(p.trial.thrust[0] == 0. && p.predicted.thrust[0] > 600.);
    assert(p.consecutive <= 1u);
    const auto before = p;
    assert(run.step(f, p) == PreviewStatus::InvalidInput && !p.voters);
    advance(f, before);
    f.lane[2].fresh = true;
    f.lane[2].sense.unavailable = 1u;
    f.lane[0].sense.unavailable = 0u;
    assert(run.step(f, p) == PreviewStatus::NoPair);
    f.lane[0].sense.unavailable = 1u;
    f.lane[1].sense.jammed = 2u;
    assert(run.step(f, p) == PreviewStatus::NoPair);
    f.lane[1].sense.jammed = 0;
    f.lane[0].frame--;
    assert(run.step(f, p) == PreviewStatus::NoPair);
    f.lane[0].frame++;
    f.limits.active = 1u;
    assert(run.step(f, p) == PreviewStatus::Unverified);
    f.limits = {};
    assert(run.step(f, p) == PreviewStatus::Transient && p.voters == 3u);
}

void jams_and_stops()
{
    auto f = cruise();
    auto previous = f.lane[0].sense.feedback;
    for (auto& s : f.lane) {
        s.sense.jammed = 1u;
        s.sense.feedback.tilt[0] -= .05;
        s.sense.feedback.tilt[1] -= .05;
    }
    DynamicRecovery jam;
    RecoveryPreview p{};
    assert(jam.start(Configuration::TiltSix, previous, 0));
    assert(jam.step(f, p) == PreviewStatus::Transient);
    assert(p.predicted.tilt[0] == f.lane[0].sense.feedback.tilt[0]);
    assert(p.predicted.tilt[1] > p.predicted.tilt[0]);
    advance(f, p);
    for (auto& s : f.lane)
        s.sense.feedback.tilt[0] += .01;
    assert(jam.step(f, p) == PreviewStatus::NoPair);

    f = cruise();
    DynamicRecovery locked;
    assert(locked.start(Configuration::TiltSix, previous, 0));
    for (auto& s : f.lane) {
        s.sense.locked_surface = 4u;
        s.demand.pitch_nm = 16000.; // one free tail has insufficient travel
    }
    for (unsigned k = 0; k < 50u; ++k) {
        assert(locked.step(f, p) == PreviewStatus::Transient);
        const auto& r = p.reviews[p.selected];
        assert((r.short_axes & 8u) && !p.consecutive && p.predicted.surface[2] == 0.);
        assert(r.reserve.nose_down_nm == 0. && r.reserve.nose_up_nm == 0.);
        advance(f, p);
    }
}

void common_review()
{
    auto f = cruise();
    DynamicRecovery run;
    assert(run.start(Configuration::TiltSix, f.lane[0].sense.feedback, 0));
    RecoveryPreview p{};
    for (unsigned k = 0; k < 3u; ++k) {
        assert(run.step(f, p) == (k == 2u ? PreviewStatus::Settled : PreviewStatus::Transient));
        assert(p.reviews[0].reserve.nose_up_nm > 20.);
        advance(f, p);
    }
    // An outlying force demand is not discarded if the voter retained it.
    // Even a perfectly tracking selected lane cannot hide its shortfall.
    f.lane[2].demand.forward_n += 200.;
    assert(run.step(f, p) == PreviewStatus::Transient);
    assert(p.voters == 7u && !p.consecutive && !p.reviews[p.selected].short_axes);
    assert(p.reviews[2].short_axes == 1u);
    advance(f, p);
    f.lane[2].demand.forward_n -= 200.;
    f.lane[1].sense.wing_fraction = .90;
    assert(run.step(f, p) == PreviewStatus::SupportShortfall && !p.consecutive);
    assert(!p.reviews[1].short_axes && p.reviews[1].support_fraction < .95);
}

void mixed_axes()
{
    auto f = cruise();
    for (auto& s : f.lane) {
        auto& m = s.sense;
        for (unsigned j = 0; j < 6u; ++j) {
            m.feedback.tilt[j] = j < 4 ? 0. : F11_HALF_PI;
            m.feedback.thrust[j] = j < 4 ? 1000. : 2000.;
        }
        s.demand = {4000., 4000.};
    }
    DynamicRecovery run;
    RecoveryPreview p{};
    assert(!run.start(Configuration::LiftFourCruiseTwo, {}, 0));
    assert(run.start(Configuration::LiftFourCruiseTwo, f.lane[0].sense.feedback, 0));
    assert(run.step(f, p) == PreviewStatus::Transient);
    assert(std::abs(p.reviews[0].predicted_error.up_n) < 1.e-6);
    assert(std::abs(p.reviews[0].predicted_error.forward_n) < 1.e-6);
    advance(f, p);
    for (auto& s : f.lane)
        s.demand = {3000., 5000.};
    assert(run.step(f, p) == PreviewStatus::Transient);
    assert(p.trial.thrust[0] > 1199. && p.trial.thrust[4] < 1801.);
    assert(p.reviews[0].short_axes == 3u); // same total, both components wrong
    advance(f, p);
    for (auto& s : f.lane)
        s.sense.jammed = 1u;
    assert(run.step(f, p) == PreviewStatus::NoPair);
}
} // namespace

int main()
{
    voting();
    jams_and_stops();
    common_review();
    mixed_axes();
}
