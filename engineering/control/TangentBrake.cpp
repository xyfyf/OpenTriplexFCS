// SPDX-License-Identifier: GPL-3.0-or-later
// Preserve the original stopping line when a rotor-load interlock pauses
// braking. Ground speed is nonnegative. Acceleration is positive forward.
#include "TangentBrake.hpp"
#include "FinalApproach.hpp"
#include "Reload.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>
#include <optional>

namespace opentriplex
{
namespace
{
constexpr double deceleration = 1.2;
constexpr double nominal_jerk = .4;
constexpr double tolerance = 1.e-9;
constexpr double capture_allowance_m = 1.;
constexpr double overrun_m = 3.;
constexpr unsigned known_flags = OT_TANGENT_ACTIVE | OT_TANGENT_PAUSED | OT_TANGENT_PEER_PAUSE |
                                 OT_TANGENT_RESHAPED | OT_TANGENT_HOLD | OT_TANGENT_UNREACHABLE |
                                 OT_TANGENT_OVERRUN | OT_TANGENT_RESTRICTED;

struct Motion {
    double speed, acceleration, distance{};

    void advance(double seconds, double jerk) noexcept
    {
        distance += seconds * (speed + seconds * (.5 * acceleration + seconds * jerk / 6.));
        speed += seconds * (acceleration + .5 * seconds * jerk);
        acceleration += seconds * jerk;
    }

    // A selected mode may leave positive acceleration or more braking
    // than the nominal plateau allows. Match it before starting a new arc.
    void release_to(double target, double& available) noexcept
    {
        const double change = target - acceleration;
        const double duration = std::abs(change) / tangent_jerk_mps3;
        const double interval = std::min(duration, available);
        advance(interval, std::copysign(tangent_jerk_mps3, change));
        if (interval == duration)
            acceleration = target;
        available -= interval;
    }

    bool reaches_zero_early() const noexcept
    {
        // A low-speed selected command may already be too strongly
        // decelerated to release fully before reaching zero speed.
        return acceleration < 0. && speed < .5 * acceleration * acceleration / tangent_jerk_mps3;
    }
};

bool stopped(const OtTangentState& s) noexcept
{
    return s.speed_mps == 0. && s.acceleration_mps2 == 0.;
}

bool reference_valid(double speed, double acceleration, double correction) noexcept
{
    if (!wing::ok(speed, 0., 80.) || !wing::bounded(acceleration, 3.) ||
        !wing::bounded(correction, .8) || (correction != 0. && (speed != 0. || acceleration != 0.)))
        return false;
    return acceleration <= 0. ||
           speed + .5 * acceleration * acceleration / tangent_jerk_mps3 <= 80. + tolerance;
}

bool valid_input(const TangentPoint& p, const OtTangentState& s) noexcept
{
    if (!wing::bounded(p.along_mps, 150.) || !wing::ok(p.horizontal_mps, 0., 150.) ||
        std::abs(p.along_mps) > p.horizontal_mps + tolerance ||
        !wing::bounded(p.remaining_m, 50000.) || p.pause_braking > 2u || p.elapsed_frames > 200u ||
        !reference_valid(p.nominal.speed, p.nominal.acceleration, 0.) ||
        !wing::ok(p.nominal.stop_distance, 0., 5000.) ||
        !wing::ok(p.nominal.distance, 0., p.nominal.stop_distance + tolerance) || s.active > 1u ||
        s.reshaped > 1u || s.restricted > 1u || s.shortage_samples > tangent_shortage_dwell ||
        (s.shortage_samples == tangent_shortage_dwell && !s.restricted) ||
        !reference_valid(s.speed_mps, s.acceleration_mps2, s.hold_acceleration_mps2))
        return false;
    if (!s.active)
        return !p.elapsed_frames && !p.published_reference && !p.holding && !s.reshaped &&
               !s.restricted && !s.shortage_samples && stopped(s) && s.hold_acceleration_mps2 == 0.;
    return p.elapsed_frames && (p.holding ? stopped(s) : s.hold_acceleration_mps2 == 0.);
}

std::optional<StoppingDistance> arc(const Motion& m, double jerk) noexcept
{
    return stopping_distance({deceleration, jerk, 0., 0.}, m.speed, -m.acceleration);
}

// Minimum reference travel at the recovery jerk limit. The measured
// term uses instantaneous full braking as an optimistic lower bound:
// it never claims that the commanded acceleration has been observed.
std::optional<double> minimum_room(const OtTangentReport& r) noexcept
{
    Motion m{r.speed_mps, r.acceleration_mps2};
    if (m.reaches_zero_early()) {
        // First positive root of v + a*t + J*t²/2 = 0. Stop integrating
        // distance here, even though acceleration still has to unwind.
        const double root = std::sqrt(
            std::max(0., m.acceleration * m.acceleration - 2. * tangent_jerk_mps3 * m.speed));
        const double duration = 2. * m.speed / (root - m.acceleration);
        m.advance(duration, tangent_jerk_mps3);
    } else {
        double settle = 3. / tangent_jerk_mps3;
        m.release_to(std::clamp(m.acceleration, -deceleration, 0.), settle);
        const auto shortest = arc(m, tangent_jerk_mps3);
        if (!shortest)
            return std::nullopt;
        m.distance += shortest->motion_m;
    }
    const double forward = std::max(0., r.along_mps);
    return std::max(m.distance, .5 * forward * forward / deceleration);
}

// Prefer the original 0.4 m/s³ ramp. If the pause spent its margin,
// use only as much extra jerk as needed to reach the fixed endpoint.
// All candidates are analytic S-curves, with no time-step search.
bool choose_arc(const Motion& m, double room, StoppingDistance& chosen, double& jerk) noexcept
{
    const double release = .5 * m.acceleration * m.acceleration / m.speed;
    double low = std::clamp(release, nominal_jerk, tangent_jerk_mps3);
    const auto gentle = arc(m, low);
    if (!gentle)
        return false;
    if (gentle->motion_m <= room) {
        chosen = *gentle;
        jerk = low;
        return true;
    }
    double high = tangent_jerk_mps3;
    const auto shortest = arc(m, high);
    if (!shortest)
        return false;
    chosen = *shortest;
    if (shortest->motion_m < room) {
        // A larger allowed jerk never increases minimum stopping travel.
        for (unsigned i = 0; i < 12; ++i) {
            const double middle = .5 * (low + high);
            const auto candidate = arc(m, middle);
            if (!candidate)
                return false;
            if (candidate->motion_m > room)
                low = middle;
            else {
                high = middle;
                chosen = *candidate;
            }
        }
    }
    jerk = high;
    return true;
}

bool recover(Motion& m, double seconds, double remaining, bool pause) noexcept
{
    if (pause || m.reaches_zero_early()) {
        // Release both signs. Once acceleration is zero, any remainder
        // of this interval is coasting at constant speed.
        m.release_to(0., seconds);
        return true;
    }
    m.release_to(std::clamp(m.acceleration, -deceleration, 0.), seconds);
    if (seconds == 0. || m.speed <= 0.)
        return true;
    StoppingDistance selected{};
    double jerk{};
    if (!choose_arc(m, remaining - m.distance, selected, jerk))
        return false;
    if (seconds >= selected.increase_s + selected.steady_s + selected.release_s) {
        m.speed = m.acceleration = 0.;
        return true;
    }
    const double rise = std::min(seconds, selected.increase_s);
    m.advance(rise, -jerk);
    seconds -= rise;
    if (seconds > 0.) {
        m.acceleration = -selected.peak_mps2;
        const double steady = std::min(seconds, selected.steady_s);
        m.advance(steady, 0.);
        m.advance(seconds - steady, jerk);
        m.acceleration = std::min(0., m.acceleration);
    }
    return true;
}

bool clock_continuous(const OtTangentState& s, const OtBrake& nominal, double dt) noexcept
{
    // A different voter may have supplied the last reference. A clock
    // advance is admissible only inside that publication's jerk bounds.
    const double previous = s.acceleration_mps2;
    const double next = nominal.acceleration;
    const double delta = nominal.speed - s.speed_mps - .5 * (previous + next) * dt;
    return std::abs(next - previous) <= tangent_jerk_mps3 * dt + 1.e-12 &&
           std::abs(delta) <= .25 * tangent_jerk_mps3 * dt * dt + 1.e-12;
}

bool step_reference(const TangentPoint& p, double dt, OtTangentState& s) noexcept
{
    if (!s.active) {
        s.active = 1u;
        s.speed_mps = p.nominal.speed;
        s.acceleration_mps2 = p.nominal.acceleration;
        s.reshaped = p.pause_braking && !stopped(s);
        return true;
    }
    if (stopped(s))
        return true;
    if (!s.reshaped && !p.pause_braking && clock_continuous(s, p.nominal, dt)) {
        s.speed_mps = p.nominal.speed;
        s.acceleration_mps2 = p.nominal.acceleration;
        return true;
    }
    s.reshaped = 1u;
    Motion m{s.speed_mps, s.acceleration_mps2};
    if (!recover(m, dt, p.remaining_m, p.pause_braking != 0u) || m.speed > 80. + tolerance)
        return false;
    s.speed_mps = std::clamp(m.speed, 0., 80.);
    s.acceleration_mps2 = m.acceleration;
    if (s.speed_mps <= 1.e-12 && std::abs(s.acceleration_mps2) <= 1.e-12)
        s.speed_mps = s.acceleration_mps2 = 0.;
    return true;
}

bool insufficient_room(const OtTangentReport& r) noexcept
{
    // Leave small position errors near an already captured stop to
    // the bounded hold loop. An overrun is checked independently.
    const bool captured =
        r.speed_mps == 0. && r.acceleration_mps2 == 0. && r.along_mps <= hover_entry_speed_mps;
    return !captured && r.margin_m < -capture_allowance_m;
}

bool monitor(const TangentPoint& p, OtTangentState& state, OtTangentReport& out) noexcept
{
    const auto room = minimum_room(out);
    if (!room)
        return false;
    out.stopping_m = *room;
    out.margin_m = p.remaining_m - *room;
    const bool shortfall = insufficient_room(out);
    if (shortfall)
        out.flags |= OT_TANGENT_UNREACHABLE;
    if (shortfall && p.elapsed_frames <= 1u)
        state.shortage_samples = wing::increment(state.shortage_samples, tangent_shortage_dwell);
    else
        state.shortage_samples = 0u;
    if (p.remaining_m < -overrun_m)
        out.flags |= OT_TANGENT_OVERRUN;
    if (state.shortage_samples == tangent_shortage_dwell || (out.flags & OT_TANGENT_OVERRUN))
        state.restricted = 1u;
    if (state.restricted)
        out.flags |= OT_TANGENT_RESTRICTED;
    out.shortage_samples = state.shortage_samples;
    return true;
}
} // namespace

bool valid_tangent_report(const OtTangentReport& r) noexcept
{
    const auto flags = r.flags;
    if (!flags)
        return !r.shortage_samples && r.along_mps == 0. && r.remaining_m == 0. &&
               r.stopping_m == 0. && r.margin_m == 0. && r.speed_mps == 0. &&
               r.acceleration_mps2 == 0. && r.hold_acceleration_mps2 == 0. && r.jerk_mps3 == 0.;
    const bool hold = flags & OT_TANGENT_HOLD;
    const bool paused = flags & OT_TANGENT_PAUSED;
    const bool stationary = r.speed_mps == 0. && r.acceleration_mps2 == 0.;
    const bool shortfall = insufficient_room(r);
    const bool overrun = r.remaining_m < -overrun_m;
    if ((flags & ~known_flags) || !(flags & OT_TANGENT_ACTIVE) ||
        !wing::bounded(r.along_mps, 150.) || !wing::bounded(r.remaining_m, 50000.) ||
        !reference_valid(r.speed_mps, r.acceleration_mps2, r.hold_acceleration_mps2) ||
        !wing::bounded(r.jerk_mps3, tangent_jerk_mps3 + tolerance) ||
        (hold ? !stationary : r.hold_acceleration_mps2 != 0.) ||
        ((flags & OT_TANGENT_PEER_PAUSE) && !paused) ||
        (paused && (!(flags & OT_TANGENT_RESHAPED) || stationary ||
                    r.acceleration_mps2 * r.jerk_mps3 > 0.)) ||
        r.shortage_samples > tangent_shortage_dwell || (!shortfall && r.shortage_samples) ||
        bool(flags & OT_TANGENT_UNREACHABLE) != shortfall ||
        bool(flags & OT_TANGENT_OVERRUN) != overrun ||
        ((overrun || r.shortage_samples == tangent_shortage_dwell) &&
         !(flags & OT_TANGENT_RESTRICTED)))
        return false;
    const auto minimum = minimum_room(r);
    return minimum && r.stopping_m == *minimum && r.margin_m == r.remaining_m - r.stopping_m;
}

bool update_tangent_brake(const TangentPoint& p, OtTangentState& state,
                          OtTangentReport& report) noexcept
{
    if (!valid_input(p, state))
        return false;
    const double dt = wing::dt * (p.published_reference ? 1u : p.elapsed_frames);
    auto next = state;
    if (!step_reference(p, dt, next))
        return false;
    OtTangentReport out{.flags = OT_TANGENT_ACTIVE,
                        .along_mps = p.along_mps,
                        .remaining_m = p.remaining_m,
                        .speed_mps = next.speed_mps,
                        .acceleration_mps2 = next.acceleration_mps2};
    if (next.reshaped)
        out.flags |= OT_TANGENT_RESHAPED;
    if (p.pause_braking && !stopped(next)) {
        out.flags |= OT_TANGENT_PAUSED;
        if (p.pause_braking == 2u)
            out.flags |= OT_TANGENT_PEER_PAUSE;
    }
    if (stopped(next) &&
        (p.holding || (!p.defer_hold && p.horizontal_mps <= hover_entry_speed_mps))) {
        out.flags |= OT_TANGENT_HOLD;
        // Never spend a second jerk allowance on the first stopped frame.
        const double step = state.active && stopped(state) ? tangent_jerk_mps3 * dt : 0.;
        const double goal = std::clamp(.25 * p.remaining_m, -.8, .8);
        auto& correction = next.hold_acceleration_mps2;
        correction = std::clamp(correction + std::clamp(goal - correction, -step, step), -.8, .8);
        out.hold_acceleration_mps2 = correction;
    }
    if (state.active)
        out.jerk_mps3 = (next.acceleration_mps2 - state.acceleration_mps2 +
                         next.hold_acceleration_mps2 - state.hold_acceleration_mps2) /
                        dt;
    if (!monitor(p, next, out) || !valid_tangent_report(out))
        return false;
    state = next;
    report = out;
    return true;
}
} // namespace opentriplex
