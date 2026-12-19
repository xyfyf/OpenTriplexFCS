// SPDX-License-Identifier: GPL-3.0-or-later
// Analytic heading and rate checks on controller inputs only.
#include "YawReference.hpp"
#include "wing_internal.h"
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
using namespace opentriplex;
constexpr double dt = F11_DT;
constexpr double pi = wing::pi;
constexpr double step = maximum_yaw_rate_rad_s * dt;

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-12);
}

YawReference apply(const YawDemand& d, F11YawHistory& history)
{
    YawReference result{};
    assert(yaw_reference(d, history, result));
    assert(history.active && history.frame == d.frame && history.yaw_rad == result.yaw_rad);
    assert(history.heading_blend == d.heading_blend);
    assert(std::abs(result.rate_rad_s) <= maximum_yaw_rate_rad_s);
    return result;
}

void wind_triangle()
{
    for (double wind : {-8., 8.}) {
        for (double acceleration : {-1.6, 1.6}) {
            // At the northbound tangent the horizontal air vector is
            // (55, -wind). The requested turn exceeds the bank budget.
            const auto tas = std::hypot(55., wind);
            OtWingInput x{.request = {.frame = 6,
                                      .intent = OT_CRUISE,
                                      .path = {.kind = OT_TANGENT, .curvature = .0006}},
                          .track = {.vn = 60.,
                                    .wind_n = 5.,
                                    .wind_e = wind,
                                    .ground_speed = 60.,
                                    .lateral_budget = 1.4},
                          .altitude = 12.,
                          .airspeed = tas,
                          .height_sp = 12.,
                          .accel_sp = acceleration,
                          .density = 1.225,
                          .mass = 2400.,
                          .support = 1.,
                          .tilt_min = 1.55,
                          .tilt_max = 1.55,
                          .tilt_command = 1.55};
            OtWing state{.frame = 5,
                         .started = 1,
                         .mode = OT_WING,
                         .stable = 60,
                         .blend = 1.,
                         .lateral_blend = 1.,
                         .heading_blend = 1.,
                         .tas = tas};
            OtTrack steady{};
            assert(ot_track(&x.request.path, &x.track, &steady));
            near(steady.yaw_rate, 55. * 1.4 / (tas * tas));
            OtWingCommand result{};
            assert(ot_wing_step(&state, &x, &result));
            assert(result.track.lateral == 1.4 && (result.flags & OT_BANK_LIMIT));
            const double expected = (55. * 1.4 + wind * acceleration) / (tas * tas);
            near(result.track.yaw_rate, expected);
            near(result.rate_ff, expected);

            // Rigid rotation by a quarter-turn must leave the scalar rate unchanged.
            x.track.vn = 0.;
            x.track.ve = 60.;
            x.track.wind_n = -wind;
            x.track.wind_e = 5.;
            near(wing::coordinated_yaw_rate(x.track, 1.4, acceleration), expected);
        }
    }
    OtTrackSample track{.vn = 20., .wind_e = 10.};
    // Opposing terms cancel before the 0.09 rad/s limit is applied.
    near(wing::coordinated_yaw_rate(track, 2.5, -2.), .06);
    near(wing::coordinated_yaw_rate(track, 2.5, 2.), .09);
    track.wind_n = 21.;
    near(wing::coordinated_yaw_rate(track, 2.5, 2.), 0.);
    track.vn = .5;
    track.wind_n = -20.;
    near(wing::coordinated_yaw_rate(track, 2.5, 2.), 0.);
}

void transfer_product_rule()
{
    for (double direction : {-1., 1.}) {
        F11YawHistory history{};
        YawDemand d{.frame = UINT32_MAX,
                    .course_rad = .42,
                    .course_rate_rad_s = .03,
                    .rotor_crab_rad = -.12,
                    .rotor_crab_rate_rad_s = .01,
                    .wing_offset_rad = -.15,
                    .wing_rate_rad_s = .065,
                    .heading_blend = .3};
        const auto previous = apply(d, history);
        near(previous.rate_rad_s, .7 * .03 + .3 * .065); // First sample has no crab history.
        ++d.frame;
        d.course_rad += .03 * dt;
        d.rotor_crab_rad += .01 * dt;
        d.wing_offset_rad += .035 * dt;
        d.heading_blend += direction * .65 * dt;
        const auto result = apply(d, history);
        assert(!result.slew_limited && !result.heading_limited);
        // Exactly the increment of the blended angle, including a
        // simultaneous turn, two moving offsets and changing authority.
        near(result.rate_rad_s, (result.yaw_rad - previous.yaw_rad) / dt);
    }
}

void wrapping_and_limits()
{
    for (double sign : {-1., 1.}) {
        F11YawHistory history{1u, 8, sign * (pi - .0001), 0.};
        YawDemand d{.frame = 9, .course_rad = sign * (-pi + .05)};
        auto y = apply(d, history);
        assert(y.slew_limited && !y.heading_limited);
        near(y.yaw_rad, sign * (-pi + step - .0001));
        near(y.rate_rad_s, sign * maximum_yaw_rate_rad_s);

        // Both signed encodings of exactly south must pick the same turn.
        history = {1u, 8, 0., 0.};
        d.course_rad = sign * pi;
        d.heading_limit_rad = pi;
        y = apply(d, history);
        near(y.yaw_rad, step);
        near(y.rate_rad_s, maximum_yaw_rate_rad_s);

        // The same shortcut is forbidden when a sector excludes south.
        history = {1u, 8, sign * 2.99, 0.};
        d.course_rad = -sign * 2.99;
        d.heading_limit_rad = 3.;
        y = apply(d, history);
        near(y.yaw_rad, sign * (2.99 - step));
        near(y.rate_rad_s, -sign * maximum_yaw_rate_rad_s);

        // Tightening a hard constraint overrides a previous position
        // outside the sector. A command into the sector remains possible.
        ++d.frame;
        d.course_rad = sign * .70;
        d.heading_limit_rad = .64;
        d.course_rate_rad_s = sign * .03;
        y = apply(d, history);
        assert(y.heading_limited && !y.slew_limited);
        near(y.yaw_rad, sign * .64);
        near(y.rate_rad_s, 0.);
        ++d.frame;
        d.course_rate_rad_s *= -1.;
        y = apply(d, history);
        near(y.rate_rad_s, -sign * .03);
        ++d.frame;
        d.course_rad = sign * .63995;
        d.course_rate_rad_s = sign * .03;
        y = apply(d, history);
        near(y.rate_rad_s, sign * .01); // Only 50 microradians remain.
    }
}

void gaps_and_fixed_heading()
{
    for (bool gap : {false, true}) {
        F11YawHistory history{1u, 10u, .17, .1};
        YawDemand d{.frame = gap ? 11u : 14u,
                    .course_rad = .13,
                    .course_rate_rad_s = .01,
                    .rotor_crab_rate_rad_s = .021,
                    .wing_offset_rad = .05,
                    .wing_rate_rad_s = .03,
                    .heading_blend = .8,
                    .frame_gap = gap};
        auto y = apply(d, history);
        near(y.yaw_rad, .17);
        near(y.rate_rad_s, .2 * .01 + .8 * .03);
        d.frame += 10;
        d.course_rad += .5;
        y = apply(d, history);
        near(y.yaw_rad, .17 + step); // Missing frames do not earn extra travel.
    }

    F11YawHistory history{};
    YawDemand fixed{.course_rad = -.2,
                    .course_rate_rad_s = -.005,
                    .rotor_crab_rad = .1,
                    .wing_offset_rad = -.3,
                    .wing_rate_rad_s = .08,
                    .heading_blend = .75,
                    .fixed_heading = true};
    const auto y = apply(fixed, history);
    near(y.yaw_rad, -.2);
    near(y.rate_rad_s, -.005);
}

void rejection_is_transactional()
{
    F11YawHistory history{1u, 7u, .1, .4};
    YawReference output{.yaw_rad = -.3, .rate_rad_s = .01};
    auto reject = [&](const YawDemand& demand) {
        assert(!yaw_reference(demand, history, output));
        assert(history.frame == 7u && history.yaw_rad == .1 && history.heading_blend == .4);
        assert(output.yaw_rad == -.3 && output.rate_rad_s == .01);
    };
    reject({.frame = 7u});
    reject({.frame = 6u});
    reject({.frame = 8u, .course_rad = NAN});
    reject({.frame = 8u, .rotor_crab_rate_rad_s = .025});
    reject({.frame = 8u, .wing_rate_rad_s = .12});
    reject({.frame = 8u, .heading_blend = 1.01});
    reject({.frame = 8u, .heading_limit_rad = -.1});
    history.active = 2u;
    reject({.frame = 8u});
}
} // namespace

int main()
{
    wind_triangle();
    transfer_product_rule();
    wrapping_and_limits();
    gaps_and_fixed_heading();
    rejection_is_transactional();
}
