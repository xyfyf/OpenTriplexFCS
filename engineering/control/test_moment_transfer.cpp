// SPDX-License-Identifier: GPL-3.0-or-later
// 交接边界的单帧观测 / Exercise the public flight law from fixed prior states.
#include "flight11.h"
#include "Reload.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>

namespace
{
constexpr OtMomentFloor minimum{.01, .01, .01};
constexpr unsigned roll = 0u, yaw = 2u;

struct Step {
    F11Law state{};
    F11Action action{};
};

struct Frame {
    F11Sense sample{.density = 1.225, .mass = 2400., .wing_fraction = .98, .winding = .5};
    F11Target target{.speed = 60., .altitude = 12.};
    F11Flight flight{.request = {.frame = 402u,
                                 .intent = OT_OUTBOUND,
                                 .path = {.kind = OT_LINE},
                                 .min_projected_support = .95},
                     .moment_floor = minimum};
    F11Law prior{};

    Frame()
    {
        sample.nav.q[0] = std::cos(.065);
        sample.nav.q[2] = std::sin(.065);
        sample.nav.v[0] = target.speed;
        sample.nav.p[2] = -target.altitude;
        sample.speed = target.speed * std::cos(.13);
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            sample.feedback.thrust[i] = 740.;
            sample.feedback.tilt[i] = 1.50;
        }
        sample.feedback.surface[2] = sample.feedback.surface[3] = .11;
        flight.previous = sample.feedback;
        prior.pitch_ref = .13;
        prior.steps = 112u;
        prior.wing = {.frame = 401u,
                      .started = 1u,
                      .mode = OT_TRANSFER,
                      .stable = 59u,
                      .elapsed = 250u,
                      .blend = .50,
                      .lateral_blend = .35,
                      .heading_blend = .25,
                      .tas = 60.};
    }

    Step run() const
    {
        Step y{.state = prior};
        assert(f11_fly(&y.state, &sample, &target, &flight, &y.action));
        assert(f11_publication_ok(&sample, &flight, &y.action));
        assert(y.state.steps == prior.steps + 1u && y.state.rate.frame == flight.request.frame);
        assert(y.state.wing.frame == flight.request.frame);
        assert(y.state.wing.mode == y.action.wing.mode);
        assert(y.state.moment_hold == y.action.moment_hold);
        return y;
    }

    void corrupt(F11Action action, auto edit) const
    {
        edit(action);
        assert(!f11_publication_ok(&sample, &flight, &action));
    }

    // Use the solved reserve of this observation. Keep the other two
    // thresholds unchanged, including the pitch requirement in conversion.
    void require_more(const Step& base, unsigned axis)
    {
        const auto& m = base.action.moments;
        assert(m.status == F11_MOMENT_SOLVED && !(m.negative_mask | m.positive_mask));
        assert(!base.action.moment_hold && (axis == roll || axis == yaw));
        const double threshold = 1.25 * std::max(m.negative_nm[axis], m.positive_nm[axis]) + 1.;
        assert(threshold < 1.e5);
        (axis == roll ? flight.moment_floor.roll_nm : flight.moment_floor.yaw_nm) = threshold;
    }
};

void acquisition(unsigned axis)
{
    Frame x;
    x.prior.speed_i = .05;
    x.prior.height_i = .02;
    const auto healthy = x.run();
    assert(healthy.state.wing.mode == OT_WING && healthy.state.wing.stable == 60u);
    assert(healthy.action.tilt_ref > x.flight.previous.tilt[0]);
    x.require_more(healthy, axis);
    assert(!f11_publication_ok(&x.sample, &x.flight, &healthy.action));

    const auto stopped = x.run();
    const auto& a = stopped.action;
    const auto& s = stopped.state;
    const auto& w = x.prior.wing;
    assert(a.moments.status == F11_MOMENT_SOLVED);
    assert((a.moments.negative_mask | a.moments.positive_mask) == (1u << axis));
    assert(std::abs(a.residual[axis + 1u]) < 1. && !(a.wing.flags & OT_VECTOR_LIMIT));
    assert(a.moment_hold && s.wing.mode == OT_TRANSFER && !s.wing.stable && s.wing.poor == 1u);
    assert(a.tilt_ref <= x.flight.previous.tilt[0]);
    assert(a.wing.tilt_ceiling <= x.flight.previous.tilt[0]);
    assert(s.wing.blend == w.blend && s.wing.lateral_blend == w.lateral_blend &&
           s.wing.heading_blend == w.heading_blend);
    // A discarded acquisition must not consume a second interval of decay.
    const double decay = 1. - w.blend * F11_DT / 2.;
    assert(s.wing.elapsed == w.elapsed + 1u);
    assert(std::abs(s.speed_i - x.prior.speed_i * decay) < 1.e-12);
    assert(std::abs(s.height_i - x.prior.height_i * decay) < 1.e-12);
    x.corrupt(a, [](auto& y) { y.moments = {}; });
    x.corrupt(a, [](auto& y) { y.moment_hold = 0u; });
    x.corrupt(a, [axis](auto& y) { y.moments.negative_mask ^= 1u << axis; });
    x.corrupt(a, [axis](auto& y) { y.moments.positive_nm[axis] += .1; });
    x.corrupt(a, [](auto& y) { y.moments.protected_up_n += 1.; });

    // A peer requesting the same hold before allocation skips the free
    // trial. Both paths must commit the very same control history.
    auto deferred = x;
    deferred.flight.defer_moments = 1u;
    const auto once = deferred.run();
    assert(once.action.moment_hold && once.action.tilt_ref == a.tilt_ref);
    assert(once.state.wing.power_i == s.wing.power_i);
    assert(once.state.wing.balance_i == s.wing.balance_i);
    assert(once.state.pitch_ref == s.pitch_ref && once.state.wing.poor == s.wing.poor);
    for (unsigned i = 0; i < 3u; ++i)
        assert(once.state.rate.integral[i] == s.rate.integral[i]);

    // Place the prior count on either side of the twentieth observation.
    x.prior.wing.stable = 0u;
    x.prior.wing.poor = 18u;
    const auto waiting = x.run();
    assert(waiting.state.wing.poor == 19u && !waiting.state.wing.returning);
    x.prior.wing.poor = 19u;
    const auto back = x.run();
    assert(back.state.wing.returning && back.action.wing.mode == OT_RELOAD);
    assert((back.action.wing.flags & OT_RETURN_LATCH) && back.action.wing.blend < w.blend);
    assert(back.action.tilt_ref < x.flight.previous.tilt[0]);
}

void return_and_release()
{
    Frame x;
    x.flight.request.intent = OT_INBOUND;
    x.prior.wing.mode = OT_WING;
    x.prior.wing.stable = 60u;
    // An inbound request at cruise trim forbids further forward travel.
    // Braking supplies a real demand to tilt back towards the rotors.
    const auto level = x.run();
    assert(level.action.tilt_ref == x.flight.previous.tilt[0]);
    x.target.acceleration = -2.1;
    const auto braking = x.run();
    assert(braking.action.tilt_ref < x.flight.previous.tilt[0]);
    x.require_more(braking, roll);
    const auto inbound = x.run();
    assert(inbound.action.wing.mode == OT_RELOAD && !inbound.action.moment_hold);
    assert((inbound.action.moments.positive_mask | inbound.action.moments.negative_mask) & 1u);
    assert(inbound.action.tilt_ref == braking.action.tilt_ref);

    // A settled hover can supply weight and hit all requested moments
    // exactly, yet have insufficient differential thrust for the next yaw.
    x.flight.request.intent = OT_VERTICAL;
    x.flight.moment_floor = minimum;
    x.target = {.altitude = 12.};
    x.sample.nav.q[0] = 1.;
    x.sample.nav.q[2] = x.sample.nav.v[0] = x.sample.speed = x.sample.wing_fraction = 0.;
    x.sample.feedback = {};
    for (double& thrust : x.sample.feedback.thrust)
        thrust = x.sample.mass * F11_G / static_cast<double>(F11_STATIONS);
    x.flight.previous = x.sample.feedback;
    x.prior.pitch_ref = 0.;
    x.prior.wing = {.frame = 401u,
                    .started = 1u,
                    .mode = OT_DECELERATE,
                    .vertical = opentriplex::rotor_takeover_samples - 1u,
                    .returning = 1u};
    const auto ready = x.run();
    assert(ready.action.wing.mode == OT_ROTOR);
    assert(ready.action.wing.reload.flags & OT_RELOAD_RELEASE);
    x.require_more(ready, yaw);
    const auto denied = x.run();
    const auto& a = denied.action;
    assert(!a.limited && !a.moment_hold && !(a.wing.flags & OT_VECTOR_LIMIT));
    assert((a.moments.positive_mask | a.moments.negative_mask) == (1u << yaw));
    assert(a.wing.mode == OT_DECELERATE && denied.state.wing.returning);
    assert(!denied.state.wing.vertical && !a.wing.reload.samples);
    assert(a.wing.reload.flags & OT_RELOAD_COMMAND_LIMIT);
    assert(!(a.wing.reload.flags & OT_RELOAD_RELEASE));
    x.corrupt(a, [](auto& y) { y.moments.negative_nm[yaw] += 1.; });
}

void climb_and_support()
{
    Frame x;
    x.flight.request.intent = OT_CRUISE;
    auto& w = x.prior.wing;
    w.mode = OT_WING;
    w.stable = 60u;
    w.blend = w.lateral_blend = w.heading_blend = .92;
    x.target.altitude = 13.;
    x.target.climb = 1.;
    x.flight.climb_accel = .2;
    x.flight.thrust_limits.active = 1u;
    for (double& upper : x.flight.thrust_limits.upper_n)
        upper = 730.;
    x.flight.moment_floor.yaw_nm = 1.e5;
    const auto capped = x.run();
    const auto& wing = capped.action.wing;
    assert(capped.action.moment_hold && wing.mode == OT_WING && wing.blend == w.blend);
    assert(wing.climb_power.flags & OT_CLIMB_POWER_LIMITED);
    assert(wing.climb_demand == 0. && wing.climb_feed_mps2 == 0.);
    const auto& force = capped.state.force_trial;
    assert(force.climb.active && force.climb.ceiling_mps == 0.);
    assert(std::abs(force.up_n - (1. - x.sample.wing_fraction) * x.sample.mass * F11_G) < 1.e-8);
    assert(force.proposed.height_mps2 == 0. && force.proposed.balance_mps == 0.);

    Frame low;
    low.flight.request.min_projected_support = 1.;
    low.sample.wing_fraction = .93;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        low.sample.feedback.thrust[i] = 1800.;
        low.flight.previous.thrust[i] = 1000.;
    }
    const auto shortfall = low.run();
    const auto& m = shortfall.action.moments;
    assert(shortfall.action.wing.rotor.combined_fraction > 1.);
    assert(shortfall.action.thrust_vector.flags & OT_VECTOR_SHORT);
    assert(m.status == F11_MOMENT_LOW_SUPPORT && m.protected_up_n < m.required_up_n);
    assert(m.negative_mask == 7u && m.positive_mask == 7u);
    assert(!shortfall.state.wing.stable && shortfall.state.wing.poor == 1u);
    low.corrupt(shortfall.action, [](auto& y) { y.moments.status = F11_MOMENT_SOLVED; });
    low.flight.moment_floor.coupled = 1u;
    const auto no_box = low.run();
    assert(no_box.action.moments.status == F11_MOMENT_LOW_SUPPORT);
    assert(no_box.action.moments.box.active && no_box.action.moments.box.short_corners == 255u);
    assert(no_box.action.moments.box.minimum_scale == 0.);
}

void joint_acquisition()
{
    Frame x;
    const auto nominal = x.run();
    const auto& m = nominal.action.moments;
    const auto floor = [&](unsigned i) {
        return .93 * std::min(m.negative_nm[i], m.positive_nm[i]);
    };
    x.flight.moment_floor = {floor(0), floor(1), floor(2)};
    const auto separate = x.run();
    assert(separate.action.wing.mode == OT_WING && !separate.action.moment_hold);

    x.flight.moment_floor.coupled = 1u;
    const auto protected_step = x.run();
    const auto& report = protected_step.action.moments;
    assert(report.status == F11_MOMENT_SOLVED && report.box.active);
    assert(!report.negative_mask && !report.positive_mask && report.box.short_corners);
    assert(protected_step.action.moment_hold && protected_step.state.wing.mode == OT_TRANSFER);
    assert(protected_step.state.wing.stable == 0u && protected_step.state.wing.poor == 1u);
    assert(protected_step.action.tilt_ref <= x.flight.previous.tilt[0]);
    x.corrupt(protected_step.action, [](auto& y) { y.moments.box.scale[3] += 1.; });
    x.corrupt(protected_step.action, [](auto& y) { y.moments.box.short_corners = 0u; });
}

void surface_allocation()
{
    for (double rate : {-.01, .01}) {
        Frame f;
        f.sample.nav.omega[2] = rate;
        const auto base = f.run().action;
        f.flight.schedule_allocation = 1u;
        const auto y = f.run().action;
        assert(base.surface_priority == 0. && y.surface_priority > .2 && y.surface_priority < .3);
        const auto spread = [](const F11Action& action) {
            const auto *t = action.command.thrust;
            return *std::max_element(t, t + 6) - *std::min_element(t, t + 6);
        };
        assert(spread(y) < spread(base));
        const auto tail = [](const F11Action& action) {
            return std::abs(action.command.surface[2] - action.command.surface[3]);
        };
        assert(tail(y) > tail(base));
        for (unsigned i = 0; i < 4; ++i) {
            assert(y.demand[i] == base.demand[i]);
            assert(std::abs(y.residual[i]) < 1.);
            assert(std::abs(y.command.surface[i] - f.flight.previous.surface[i]) <=
                   F11_SURFACE_STEP_RAD + 1.e-12);
        }
        f.corrupt(y, [](auto& action) { action.surface_priority += .01; });
        f.flight.request.await_readback_pair = 1u;
        assert(f.run().action.surface_priority == 0.);
    }
}

void invalid_configuration()
{
    Frame x;
    x.flight.moment_floor = {};
    const auto disabled = x.run();
    assert(disabled.action.moments.status == F11_MOMENT_OFF && !disabled.action.moment_hold);
    x.corrupt(disabled.action, [](auto& y) { y.moments.positive_nm[roll] = 1.; });
    const auto reject = [&](OtMomentFloor floor, double support = .95, unsigned defer = 0u) {
        auto flight = x.flight;
        flight.moment_floor = floor;
        flight.request.min_projected_support = support;
        flight.defer_moments = defer;
        Step y{.state = x.prior, .action = disabled.action};
        unsigned char saved[sizeof y];
        std::memcpy(saved, &y, sizeof y);
        assert(!f11_fly(&y.state, &x.sample, &x.target, &flight, &y.action));
        assert(std::memcmp(saved, &y, sizeof y) == 0);
        assert(!f11_publication_ok(&x.sample, &flight, &y.action));
    };
    reject(minimum, 0.);
    reject({0., 1., 1.});
    reject({1., .009, 1.});
    reject({1., 1., 100001.});
    reject({std::numeric_limits<double>::quiet_NaN(), 1., 1.});
    reject({}, .95, 1u);
    reject(minimum, .95, 2u);
}
} // namespace

int main()
{
    acquisition(roll);
    acquisition(yaw);
    return_and_release();
    climb_and_support();
    joint_acquisition();
    surface_allocation();
    invalid_configuration();
}
