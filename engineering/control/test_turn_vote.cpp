// SPDX-License-Identifier: GPL-3.0-or-later
// 调速表决 / Fixed sensor readings at a known station, without a plant.
#include "ProtectionVote.hpp"
#include "TurnDirector.hpp"
#include "vote11.h"
#include <cassert>
#include <cmath>
#include <cstring>

namespace
{
constexpr double pitch = .13;
constexpr double cruise = 60.;
constexpr OtRoute corner{
    .fix = {{0., -4000., 12., 0.}, {6200., -4000., 12., 3600.}, {6200., 4800., 12., 0.}},
    .count = 3,
    .entry = OT_FROM_CRUISE,
    .speed = cruise,
    .wind_speed_margin_mps = 8.};

// The first tangent ends at north 2600 m. Supply an already established
// wing controller so only the frame under review needs to be calculated.
struct Frame {
    F11Pilot pilot{};
    F11PilotInput input{.frame = 1u, .sample_frame = {1u, 1u, 1u}, .valid = 7u};
    F11PilotOutput output{};

    explicit Frame(unsigned valid = 7u, const OtRoute& path = corner)
    {
        input.valid = valid;
        F11Actuators previous{};
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            previous.tilt[i] = F11_HALF_PI;
            previous.thrust[i] = 740.;
        }
        previous.surface[2] = previous.surface[3] = .11;
        assert(f11_pilot_init(&pilot, &path, &previous, input.frame) == OT_PLAN_OK);
        for (unsigned i = 0; i < 3; ++i) {
            auto& lane = pilot.lane[i];
            lane.route = {.started = 1u, .phase = OT_ENROUTE};
            lane.control.pitch_ref = pitch;
            lane.control.wing = {.started = 1u,
                                 .mode = OT_WING,
                                 .stable = 60,
                                 .blend = 1.,
                                 .lateral_blend = 1.,
                                 .heading_blend = 1.};
            auto& m = input.lane[i];
            m.nav.p[0] = 1950.;
            m.nav.p[1] = -4000.;
            m.nav.p[2] = -12.;
            m.nav.v[0] = cruise;
            m.density = 1.225;
            m.mass = 2400.;
            m.winding = .50;
            m.wing_fraction = .98;
            m.feedback = previous;
            wind(i, -14., -14.);
        }
    }

    void wind(unsigned lane, double north, double east)
    {
        auto& m = input.lane[lane];
        m.wind[0] = north;
        m.wind[1] = east;
        const double vn = m.nav.v[0] - north, ve = m.nav.v[1] - east;
        const double half = .5 * std::atan2(ve, vn);
        m.nav.q[0] = std::cos(half) * std::cos(.5 * pitch);
        m.nav.q[1] = -std::sin(half) * std::sin(.5 * pitch);
        m.nav.q[2] = std::cos(half) * std::sin(.5 * pitch);
        m.nav.q[3] = std::sin(half) * std::cos(.5 * pitch);
        const double tas = std::hypot(vn, ve);
        pilot.lane[lane].control.wing.tas = tas;
        m.speed = tas * std::cos(pitch);
    }

    void accept()
    {
        const auto before = pilot.previous;
        assert(f11_pilot_step(&pilot, &input, &output) == F11_PILOT_OK);
        assert(output.computed == input.valid && (output.votes & (1u << output.selected)));
        const F11Flight flight{.request = output.target.request, .previous = before};
        assert(f11_publication_ok(&input.lane[output.selected], &flight, &output.action));
        assert(m11_commands_equal(&pilot.previous, &output.action.command));
        assert(pilot.last_selected == output.selected);
    }

    void refuse()
    {
        F11Pilot original;
        F11PilotOutput prior;
        std::memcpy(&original, &pilot, sizeof original);
        std::memcpy(&prior, &output, sizeof prior);
        assert(f11_pilot_step(&pilot, &input, &output) == F11_PILOT_CONSENSUS);
        assert(!std::memcmp(&original, &pilot, sizeof pilot));
        assert(!std::memcmp(&prior, &output, sizeof output));
    }
};

void shared_speed_interval()
{
    // All references are nearly 60 m/s on the first jerk step. The
    // ultimate ground-speed target must still satisfy the tightest arc.
    for (unsigned strict = 0; strict < 3u; ++strict) {
        const unsigned pair = 7u ^ (1u << ((strict + 1u) % 3u));
        for (unsigned voters : {pair, 7u}) {
            // The common upper bound may move by more than the issued
            // speed tolerance while the first jerk step is identical.
            for (double headwind : {14.05, 14.5}) {
                Frame upper(voters);
                upper.wind(strict, -headwind, -headwind);
                upper.accept();
                const auto& descending = upper.output.guidance.turn;
                assert(upper.output.votes == voters && upper.output.selected == strict);
                const double bound = 77. - std::hypot(headwind, headwind);
                assert(std::abs(descending.goal_mps - bound) < 1.e-9);
                assert(descending.speed_mps > descending.max_ground_mps);
                assert(descending.speed_mps < cruise && descending.acceleration_mps2 == -.003);
            }

            Frame lower(voters);
            for (unsigned i = 0; i < 3u; ++i) {
                const double wind = i == strict ? 6.05 : 6.;
                lower.wind(i, wind, wind);
            }
            lower.accept();
            const auto& rising = lower.output.guidance.turn;
            assert(lower.output.votes == voters && lower.output.selected == strict);
            assert(rising.goal_mps == rising.min_ground_mps && rising.speed_mps < rising.goal_mps);
            assert(rising.speed_mps > cruise && rising.acceleration_mps2 == .003);
        }
    }
}

void authority()
{
    for (unsigned held = 0; held < 3u; ++held) {
        const unsigned others = 7u ^ (1u << held);
        Frame full;
        full.pilot.lane[held].control.wing.poor = 1u;
        full.accept();
        assert(full.output.votes == others && full.output.quarantine == (1u << held));
        assert(full.output.target.speed < cruise);

        Frame minority;
        for (unsigned i = 0; i < 3u; ++i)
            minority.pilot.lane[i].control.wing.poor = i == held ? 0u : 1u;
        minority.accept();
        assert(minority.output.votes == others && minority.output.target.speed == cruise);
        assert(minority.output.guidance.turn.flags & OT_TURN_NO_AUTHORITY);

        const unsigned peer = (held + 1u) % 3u;
        Frame pair((1u << held) | (1u << peer));
        pair.pilot.lane[held].control.wing.poor = 1u;
        pair.accept();
        assert(pair.output.selected == held && pair.output.target.speed == cruise);
        assert(pair.output.guidance.turn.flags & OT_TURN_NO_AUTHORITY);

        // The held lane cannot issue its peer's tighter destination.
        // The authorized lane cannot override the hold. Do not splice.
        Frame conflict((1u << held) | (1u << peer));
        conflict.pilot.lane[held].control.wing.poor = 1u;
        conflict.wind(peer, -14.05, -14.05);
        conflict.refuse();
    }
}

void combined_limits()
{
    // 一路限制爬升，另一路限制弯速。Only a third proposal that
    // satisfies both can provide the entire command without splicing.
    for (unsigned joint = 0; joint < 3u; ++joint) {
        const unsigned climb = (joint + 1u) % 3u;
        const unsigned speed = (joint + 2u) % 3u;
        Frame test(7u ^ (1u << joint));
        for (unsigned i = 0; i < 3u; ++i) {
            test.input.lane[i].nav.p[2] += .15;
            test.pilot.lane[i].control.wing.energy_guard = {
                .active = 1u, .held = 1u, .ceiling_mps = i == speed ? .05 : .01};
            if (i != climb)
                test.wind(i, -14.05, -14.05);
        }
        test.refuse();
        test.input.valid = 7u;
        test.accept();
        const auto& r = test.output.guidance.turn;
        assert(test.output.votes == 7u && test.output.selected == joint);
        assert(test.output.action.wing.energy_guard.limiting);
        assert(test.output.action.wing.climb_demand == .01);
        assert((r.flags & OT_TURN_NO_AUTHORITY) && r.speed_mps == cruise);
        assert(std::abs(r.goal_mps - (77. - std::hypot(14.05, 14.05))) < 1.e-9);
    }
}

void blocked_turns()
{
    // Both flags raise the wind interlock. Only the late turn still
    // has an admissible goal. The missing interval has no speed sample.
    for (unsigned impossible : {1u, 3u, 6u, 7u}) {
        Frame test;
        for (unsigned i = 0; i < 3u; ++i) {
            test.input.lane[i].nav.p[0] = 2510.;
            test.wind(i, 0., impossible & (1u << i) ? -20.2 : -20.);
        }
        test.accept();
        const auto& r = test.output.guidance.turn;
        assert(test.output.target.request.wind_blocked && opentriplex::turn_blocked(r));
        if (impossible == 1u) {
            assert(test.output.votes == 6u && (r.flags & OT_TURN_ENTRY_SHORT));
            assert(r.goal_mps == 57. && r.speed_mps < cruise);
        } else {
            assert(test.output.votes == impossible && (r.flags & OT_TURN_NO_SPEED));
            assert(r.goal_mps == 0. && r.speed_mps == cruise);
        }
    }
    Frame split(3u);
    split.input.lane[0].nav.p[0] = split.input.lane[1].nav.p[0] = 2510.;
    split.wind(0, 0., -20.2);
    split.wind(1, 0., -20.);
    split.refuse();
}

void preview_edge()
{
    // The preview horizon on this plan is 1530.026... m. A 4 cm split
    // straddles its start while both positions remain on the same line.
    for (unsigned first : {0u, 1u}) {
        Frame quiet(3u);
        Frame adjusting(3u);
        for (unsigned i = 0; i < 2u; ++i) {
            const double north = i == first ? 1070. : 1069.96;
            quiet.input.lane[i].nav.p[0] = adjusting.input.lane[i].nav.p[0] = north;
            quiet.wind(i, 0., 0.);
        }
        quiet.accept();
        assert(quiet.output.votes == 3u && quiet.output.target.speed == cruise);
        adjusting.refuse();
    }
}

void interval_boundary()
{
    Frame arc;
    Frame line;
    for (unsigned i = 0; i < 3u; ++i) {
        arc.input.lane[i].nav.p[0] = 1070.;
        line.input.lane[i].nav.p[0] = 1069.96;
        arc.wind(i, 0., 0.);
        line.wind(i, 0., 0.);
    }
    arc.accept();
    line.accept();
    const auto& plan = arc.pilot.plan;
    auto& upper = arc.output.guidance;
    auto lower = upper;
    const wing::TurnReference a{arc.output.target, upper}, b{arc.output.target, lower};
    const wing::TurnReference straight{line.output.target, line.output.guidance};
    assert(wing::compatible_turns(plan, a, straight, true));
    line.output.guidance.wind.status = OT_WIND_OFF;
    assert(!wing::compatible_turns(plan, a, straight, true));
    line.output.guidance.wind.status = OT_WIND_NOMINAL;
    lower.turn.flags |= OT_TURN_REJOIN;
    assert(!wing::compatible_turns(plan, b, straight, true));
    assert(wing::compatible_turns(plan, a, b, false));
    lower.turn.flags &= ~unsigned(OT_TURN_REJOIN);

    // 闭区间仅一处重合。Both lanes may issue the shared endpoint.
    // A one-ULP gap must never be absorbed into a numeric tolerance.
    upper.turn.max_ground_mps = lower.turn.min_ground_mps = cruise;
    assert(wing::compatible_turns(plan, a, b, true));
    assert(wing::respects_turn(a, b) && wing::respects_turn(b, a));
    lower.turn.goal_mps = lower.turn.min_ground_mps = std::nextafter(cruise, 75.);
    assert(!wing::compatible_turns(plan, a, b, true));
    assert(!wing::respects_turn(a, b) && !wing::respects_turn(b, a));
    lower.turn.min_ground_mps = cruise;
    assert(wing::compatible_turns(plan, a, b, true));
    assert(wing::respects_turn(a, b) && !wing::respects_turn(b, a));

    // Reject contradictory evidence before applying any preference.
    lower.turn.flags |= OT_TURN_INSIDE;
    assert(!wing::compatible_turns(plan, a, b, true));
    lower = upper;
    lower.turn.first_leg = 0u;
    assert(!wing::compatible_turns(plan, a, b, true));
}

OtRoute reverse_route()
{
    constexpr double change = .4, radius = 3000.;
    const double length = 2. * radius * std::tan(.5 * change) + 50.;
    const double n = 3000. + length * std::cos(change), e = length * std::sin(change);
    return {.fix = {{0., 0., 12., 0.},
                    {3000., 0., 12., radius},
                    {n, e, 12., radius},
                    {n + 4400., e, 12., 0.}},
            .count = 4,
            .entry = OT_FROM_CRUISE,
            .speed = cruise,
            .wind_speed_margin_mps = 10.};
}

void second_arc(Frame& test, unsigned i, double position, double speed, double wind = 0.)
{
    const auto& arc = test.pilot.plan.leg[3];
    auto& lane = test.pilot.lane[i];
    lane.route.leg = 3u;
    lane.director = {.axes = OT_SPEED_AXIS, .speed_mps = speed, .wind_active = 1u};
    const double course = arc.start_course + position / arc.path.radius;
    auto& nav = test.input.lane[i].nav;
    nav.p[0] = arc.path.north + arc.path.radius * std::sin(course);
    nav.p[1] = arc.path.east - arc.path.radius * std::cos(course);
    nav.v[0] = speed * std::cos(course);
    nav.v[1] = speed * std::sin(course);
    test.wind(i, wind, 0.);
}

void leaving_reverse_turn()
{
    // 反向连弯之间的直线仅 50 m。The previous arc leaves the 90 m
    // roll preview 40 m into the second turn. Both lanes still fly leg 3.
    // At this mass the lift floor is 54.024 m/s and reversal rate caps
    // speed at 54.160 m/s. Start inside both limits on either side.
    constexpr double accepted = 54.1;
    for (unsigned outgoing : {0u, 1u}) {
        Frame test(3u, reverse_route());
        for (unsigned i = 0; i < 2; ++i)
            second_arc(test, i, i == outgoing ? 39.99 : 40.01, accepted);
        test.accept();
        const auto& r = test.output.guidance.turn;
        assert(test.output.votes == 3u && test.output.target.leg == 3u);
        assert((r.flags & OT_TURN_INSIDE) && r.last_leg == 3u);
        assert(!opentriplex::turn_blocked(r));
        assert(r.goal_mps == accepted && r.speed_mps == accepted);
        assert(bool(r.flags & OT_TURN_ROLLOUT) == (test.output.selected == outgoing));
    }
}

void cyclic_support()
{
    // A rejects B's climb. B rejects C's high speed on a reversal.
    // C rejects A's low speed under a small tailwind. Each pair has
    // one whole solution, but none of the three satisfies both peers.
    Frame all(7u, reverse_route());
    second_arc(all, 0u, 40.01, 54.08);
    second_arc(all, 1u, 39.99, 54.14);
    second_arc(all, 2u, 40.01, 54.18, .09);
    for (unsigned i = 0; i < 3u; ++i) {
        if (i < 2u)
            all.input.lane[i].nav.p[2] += .15;
        all.pilot.lane[i].control.wing.energy_guard = {
            .active = 1u, .held = 1u, .ceiling_mps = i ? .05 : .01};
    }
    all.refuse();
    for (unsigned spare = 0; spare < 3u; ++spare) {
        const unsigned pair = 7u ^ (1u << spare);
        const unsigned winner = (spare + 1u) % 3u;
        auto live = all;
        live.input.valid = pair;
        live.accept();
        assert(live.output.votes == pair && live.output.selected == winner);
        auto recovery = all;
        recovery.pilot.quarantine = 1u << spare;
        recovery.pilot.lane[spare].healthy = 19u;
        recovery.accept();
        assert(recovery.output.votes == pair && recovery.output.selected == winner);
        assert(recovery.output.quarantine == (1u << spare));
        assert(!recovery.pilot.lane[spare].healthy);
    }
}
} // namespace

int main()
{
    shared_speed_interval();
    authority();
    combined_limits();
    blocked_turns();
    preview_edge();
    interval_boundary();
    leaving_reverse_turn();
    cyclic_support();
}
