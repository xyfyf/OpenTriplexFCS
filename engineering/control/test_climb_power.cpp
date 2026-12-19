// SPDX-License-Identifier: GPL-3.0-or-later
// 单帧固定翼用例 / Cap positive climb without synthesizing a descent.
#include "ClimbPower.hpp"
#include "ClimbReview.hpp"
#include "ProtectionVote.hpp"
#include "flight11.h"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;

ClimbRequest level()
{
    return {.path = {.status = OT_PATH_POWER_USABLE,
                     .tas_mps = 60.,
                     .axial_fraction = 1.,
                     .minimum_air_force_n = 3000.,
                     .maximum_air_force_n = 4800.},
            .mass_kg = 2400.,
            .density_kg_m3 = 1.225,
            .requested_mps = 2.};
}

void budgets()
{
    auto x = level();
    auto a = limit_climb(x);
    assert(a && a->permitted_mps > 0. && a->permitted_mps < 2.);
    assert(a->flags == (OT_CLIMB_POWER_ACTIVE | OT_CLIMB_POWER_LIMITED));
    x.wind_down_mps = .3;
    auto b = limit_climb(x);
    assert(b && std::abs(b->permitted_mps - a->permitted_mps + .3) < 1.e-10);
    x.tas_rate_mps2 = .05;
    auto c = limit_climb(x);
    assert(c && std::abs(c->maximum_ground_climb_mps - b->maximum_ground_climb_mps +
                         60. * .05 / F11_G) < 1.e-10);
    assert(c->kinetic_w == 7200.);
    x.tas_rate_mps2 = .6;
    auto d = limit_climb(x);
    assert(d && (d->flags & OT_CLIMB_POWER_BELOW_LEVEL));
    assert(d->maximum_ground_climb_mps < 0. && d->permitted_mps == 0.);
    x.requested_mps = -1.;
    d = limit_climb(x);
    assert(d && d->permitted_mps == -1.);
    x = level();
    x.path.minimum_air_force_n = 4700.;
    x.requested_mps = 0.;
    d = limit_climb(x);
    assert(d && (d->flags & OT_CLIMB_POWER_ABOVE_LEVEL) && d->permitted_mps == 0.);
    x = level();
    x.path.tas_mps = 45.;
    d = limit_climb(x);
    assert(d && (d->flags & OT_CLIMB_POWER_LOW_LIFT));
    assert(d->permitted_mps == 0. && d->drag_n == 0.);
    x.path = {.status = OT_PATH_POWER_NO_AXIS};
    d = limit_climb(x);
    assert(d && (d->flags & OT_CLIMB_POWER_UNAVAILABLE) && d->ceiling_mps == 0.);
    auto bad = *d;
    bad.path.tas_mps = 50.;
    assert(!valid_climb_power(bad));
    x = level();
    x.tas_rate_mps2 = std::numeric_limits<double>::quiet_NaN();
    assert(!limit_climb(x));
    x = level();
    x.path.minimum_air_force_n = 5100.;
    assert(!limit_climb(x));
    assert(!power_governs_climb(OT_TRANSFER, 0u, .95, false));
    assert(!power_governs_climb(OT_WING, OT_OVERSPEED, 1., true));
    assert(power_governs_climb(OT_WING, OT_OVERSPEED, 1., false));
    assert(!power_governs_climb(OT_WING, OT_RETURN_LATCH, 1., false));
    assert(!power_governs_climb(OT_WING, 0u, .89, false));
}

struct Established {
    F11Sense m{.density = 1.225, .mass = 2400., .wing_fraction = .99, .winding = .5};
    F11Flight flight{.request = {.frame = 101u,
                                 .intent = OT_CRUISE,
                                 .path = {.kind = OT_LINE},
                                 .min_projected_support = .95}};
    F11Target target{.speed = 60., .altitude = 12.};
    F11Law state{};
    F11Action output{};
    Established()
    {
        m.nav.q[0] = std::cos(.065);
        m.nav.q[2] = std::sin(.065);
        m.nav.v[0] = 60.;
        m.nav.p[2] = -11.;
        m.speed = 60. * std::cos(.13);
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            m.feedback.thrust[i] = 740.;
            m.feedback.tilt[i] = F11_HALF_PI;
        }
        m.feedback.surface[2] = m.feedback.surface[3] = .11;
        flight.previous = m.feedback;
        flight.thrust_limits = ThrustLimits::uniform(730.).encode();
        state.pitch_ref = .13;
        state.wing = {.frame = 100u,
                      .started = 1u,
                      .mode = OT_WING,
                      .stable = 60u,
                      .blend = 1.,
                      .lateral_blend = 1.,
                      .heading_blend = 1.,
                      .tas = 60.};
    }
    void run()
    {
        assert(f11_fly(&state, &m, &target, &flight, &output));
        assert(f11_publication_ok(&m, &flight, &output));
        assert(output.wing.mode == OT_WING);
    }
};

void managed_limits()
{
    Established test;
    test.flight.climb_accel = .5;
    test.run();
    const auto& branch = test.output.wing;
    const auto& power = branch.climb_power;
    assert(power.flags & OT_CLIMB_POWER_LIMITED);
    assert(power.flags & OT_CLIMB_POWER_BELOW_LEVEL);
    assert(power.requested_mps > 0. && power.permitted_mps == 0.);
    assert(branch.climb_demand == 0. && branch.vertical_accel == 0.);
    assert(test.state.wing.balance_i == 0.);
    assert((branch.flags & OT_POWER_LIMIT) && (branch.flags & OT_CLIMB_LIMIT));
    assert(power.maximum_excess_w < 0. && branch.thrust_accel > 0.);

    const auto forged = [&](auto edit) {
        auto changed = test.output;
        edit(changed.wing.climb_power);
        assert(!f11_publication_ok(&test.m, &test.flight, &changed));
    };
    forged([](auto& r) { r.path.maximum_air_force_n += 1.; });
    forged([](auto& r) { r.maximum_excess_w += 1.; });
    forged([](auto& r) { r.maximum_ground_climb_mps -= .1; });
    forged([](auto& r) { r.flags ^= OT_CLIMB_POWER_BELOW_LEVEL; });
    forged([](auto& r) { r = {}; });

    Established relaxed;
    relaxed.flight.thrust_limits = {};
    relaxed.run();
    assert(relaxed.output.wing.climb_power.flags == OT_CLIMB_POWER_ACTIVE);
    assert(relaxed.output.wing.climb_demand > 0.);
    assert(relaxed.state.wing.balance_i > 0.);
    assert(!wing::respects_guards(relaxed.output.wing, branch));
    assert(wing::respects_guards(branch, relaxed.output.wing));

    Established scalar;
    scalar.flight.request.min_projected_support = 0.;
    scalar.run();
    assert(same_climb_power(scalar.output.wing.climb_power, {}));
    assert(scalar.output.wing.climb_demand > 0.);
}

void reference_or_actual_overspeed()
{
    Established high_target;
    high_target.m.nav.v[0] = 54.;
    high_target.m.wind[0] = -6.;
    high_target.m.nav.p[2] = -12.;
    high_target.target = {.speed = 75., .altitude = 24., .climb = 1.};
    const auto before = high_target.state;
    high_target.run();
    const auto& y = high_target.output.wing;
    assert((y.flags & OT_OVERSPEED) && !(high_target.state.wing.protection & OT_OVERSPEED));
    assert(y.tas_sp == 77. && y.tas < 61.);
    assert(y.energy_guard.history.active && (y.climb_power.flags & OT_CLIMB_POWER_LIMITED));
    assert(y.climb_demand == 0. && y.climb_power.requested_mps > 0.);
    EnergyReference reference{.frame = 101u,
                              .measured_protection = y.measured_protection,
                              .target_height_m = 24.,
                              .target_climb_mps = 1.,
                              .target_tas_mps = y.tas_sp,
                              .total_error_j_kg = y.energy,
                              .requested_climb_mps = y.climb_power.requested_mps};
    assert(original_climb_matches(high_target.m, before, reference));
    reference.requested_climb_mps = 2.;
    assert(!original_climb_matches(high_target.m, before, reference));
    auto changed = high_target.output;
    changed.wing.climb_power = {};
    assert(!f11_publication_ok(&high_target.m, &high_target.flight, &changed));

    Established measured;
    measured.m.speed = 80. * std::cos(.13);
    measured.m.nav.v[0] = measured.state.wing.tas = 80.;
    measured.target.speed = 75.;
    measured.run();
    assert(measured.state.wing.protection & OT_OVERSPEED);
    assert(!measured.output.wing.energy_guard.history.active);
    assert(!measured.output.wing.climb_power.flags);
    assert(measured.output.wing.climb_demand >= .2);
}

void mixed_authority()
{
    for (const bool height_error : {false, true}) {
        Established test;
        auto& prior = test.state.wing;
        prior.blend = prior.lateral_blend = prior.heading_blend = .92;
        test.m.wing_fraction = .98;
        test.m.nav.p[2] = -12.;
        test.target.altitude = height_error ? 13. : 12.;
        test.target.climb = height_error ? 1. : 0.;
        test.flight.climb_accel = .2;
        test.run();
        const auto& y = test.output.wing;
        assert(y.blend > .90 && y.blend < 1.);
        assert(y.climb_power.ceiling_mps == 0. && y.climb_feed_mps2 == 0.);
        const auto& force = test.state.force_trial;
        const double up = force.up_n / test.m.mass + (test.m.wing_fraction - 1.) * F11_G;
        assert(std::abs(up) < 1.e-10 && y.vertical_accel == 0.);
        assert(force.proposed.height_mps2 == 0. && test.state.height_i == 0.);
    }
}

void crossed_vertical_wind()
{
    Established free, capped;
    for (auto *test : {&free, &capped}) {
        test->m.nav.p[2] = -12.;
        test->m.wing_fraction = .98;
        test->flight.climb_accel = .2;
        test->flight.thrust_limits = ThrustLimits::uniform(750.).encode();
    }
    capped.m.wind[2] = .06;
    free.run();
    capped.run();
    const auto& a = free.output.wing;
    const auto& b = capped.output.wing;
    assert(a.climb_feed_mps2 == .2 && b.climb_feed_mps2 == 0.);
    assert(a.climb_power.ceiling_mps > 0. && b.climb_power.ceiling_mps == 0.);
    assert(!wing::respects_guards(a, b) && wing::respects_guards(b, a));
    assert(wing::compare_protection(a, b, true) == wing::Preference::Second);
    const auto& bound = capped.state.force_trial.climb;
    const auto review = [&](const F11ClimbConstraint& c, const OtWingCommand& proposal, bool vote) {
        return review_climb_vote(capped.m, capped.state, capped.flight.previous,
                                 capped.flight.thrust_limits, .95, c,
                                 {proposal.climb_demand, proposal.climb_feed_mps2, vote});
    };
    assert(bound.active && bound.ceiling_mps == 0.);
    assert(review(bound, b, true) && !review(bound, a, true));
    assert(review(bound, a, false));
    auto wrong = bound;
    wrong.ceiling_mps += .01;
    assert(!review(wrong, b, true));
    wrong = bound;
    wrong.tas_rate_mps2 += .001;
    assert(!review(wrong, b, true));
    assert(!review({}, b, true));
    auto forged = free.output;
    forged.wing.climb_feed_mps2 = 0.;
    assert(!f11_publication_ok(&free.m, &free.flight, &forged));
}
} // namespace

int main()
{
    budgets();
    managed_limits();
    reference_or_actual_overspeed();
    mixed_authority();
    crossed_vertical_wind();
}
