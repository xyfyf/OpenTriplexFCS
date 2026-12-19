// SPDX-License-Identifier: GPL-3.0-or-later
// Single reference updates and analytic handoffs. No aircraft model.
#include "wing_internal.h"
#include <cassert>
#include <cmath>
#include <initializer_list>

namespace
{
constexpr double dt = wing::dt;
constexpr double jerk = .6;
constexpr double step = jerk * dt;

void near(double v, double expected)
{
    assert(std::abs(v - expected) < 1.e-12);
}

struct Speed {
    double v, a;

    bool advance(double goal)
    {
        const auto old = *this;
        const bool reached = wing::capture(v, a, goal, 0., 1.2, jerk, 40., 75.);
        assert(std::abs(a - old.a) <= step + 1.e-14);
        assert(v >= 40. && v <= 75. && std::abs(a) <= 1.2);
        near(v, old.v + .5 * (old.a + a) * dt);
        if (reached)
            assert(a == 0. && v == goal);
        return reached;
    }
};

void no_terminal_jump()
{
    for (double sign : {-1., 1.}) {
        Speed x{60., 0.};
        const double goal = 60. + sign * .000014;
        // Even two opposing jerk pulses within one frame could only
        // move .6*dt^2/4 with both endpoint accelerations zero.
        assert(!x.advance(goal));
        near(x.v, 60. + sign * .000007);
        near(x.a, sign * .0028);
        assert(x.advance(goal));
        assert(x.advance(goal));

        // A nonzero acceleration needs its release area even if the
        // requested ground speed already equals the last speed command.
        x = {60., sign * step};
        assert(!x.advance(60.));
        near(x.v, 60. + sign * .5 * step * dt);
        near(x.a, 0.);
        assert(!x.advance(60.));
        assert(x.advance(60.));
    }
}

void fractional_release()
{
    for (double sign : {-1., 1.}) {
        // Exact trapezoids through rates d, 1.5d, .5d, 0. The final
        // fractional release consumes a full sample at reduced jerk.
        Speed x{60., sign * step};
        const double target = x.v + sign * 2.5 * step * dt;
        assert(!x.advance(target));
        near(x.a, sign * 1.5 * step);
        assert(!x.advance(target));
        near(x.a, sign * .5 * step);
        assert(x.advance(target));
    }
}

void physical_edges()
{
    for (double sign : {-1., 1.}) {
        // A wind hold refreshes its target from the previous publication.
        // An acceleration below one jerk step must stop without alternating
        // its sign or exceeding the unavoidable release excursion.
        double held = 60., rate = sign * .001;
        const double bound = held + .5 * rate * std::abs(rate) / jerk;
        assert(!wing::capture(held, rate, held, 0., 1.2, jerk, 40., 75.));
        assert(held == bound && rate == 0.);
        assert(wing::capture(held, rate, held, 0., 1.2, jerk, 40., 75.));

        const double edge = sign > 0. ? 75. : 40.;
        double speed = edge - sign * .000001;
        double accel = sign * .001;
        // An inherited state has enough room for a 2 ms release and
        // coast, but not a full 5 ms trapezoid. A short pulse is legal.
        assert(wing::capture(speed, accel, edge, 0., 1.2, jerk, 40., 75.));
        assert(speed == edge && accel == 0.);

        // The endpoints of the ordinary reversing ramp would both fit.
        // Its interior speed extremum would cross the hard edge.
        speed = edge - sign * .000001;
        accel = sign * .001;
        const double release = speed + .5 * accel * std::abs(accel) / jerk;
        const double inbound = edge - sign * .000003;
        assert(!wing::capture(speed, accel, inbound, 0., 1.2, jerk, 40., 75.));
        near(speed, release);
        assert(accel == 0. && speed > 40. && speed < 75.);
        Speed x{speed, accel};
        assert(!x.advance(inbound));
        assert(x.advance(inbound));
    }
}

void moving_target()
{
    for (double sign : {-1., 1.}) {
        double height = 20., climb = sign * .50;
        double target = height + dt * climb + sign * .000009;
        assert(!wing::capture(height, climb, target, sign * .5, 2., .5, 2., 80.));
        near(climb, sign * (.5 + .000009 / dt));
        near(height, 20. + sign * (.5 * dt + .0000045));
        target += sign * .5 * dt;
        assert(wing::capture(height, climb, target, sign * .5, 2., .5, 2., 80.));
        assert(height == target && climb == sign * .5);

        // A bending vertical reference may use a small reachable area
        // between two equal, unsaturated endpoint climb rates.
        target += sign * (.5 * dt + .000002);
        assert(wing::capture(height, climb, target, sign * .5, 2., .5, 2., 80.));
        assert(height == target && climb == sign * .5);

        // At the rate ceiling there is no headroom for that extra area.
        climb = sign * 2.;
        target = height + sign * (2. * dt + .000002);
        const double prior = height;
        assert(!wing::capture(height, climb, target, sign * 2., 2., .5, 2., 80.));
        near(height, prior + sign * 2. * dt);
        assert(climb == sign * 2.);

        // Do not join a moving target at the hard height stop with
        // non-zero outward velocity, even if its endpoint looks exact.
        target = sign > 0. ? 80. : 2.;
        height = target - sign * .5 * .002 * dt;
        climb = 0.;
        assert(!wing::capture(height, climb, target, sign * .002, 2., .5, 2., 80.));
        assert(sign * (target - height) >= climb * climb - 1.e-12);
    }
}
} // namespace

int main()
{
    no_terminal_jump();
    fractional_release();
    physical_edges();
    moving_target();
}
