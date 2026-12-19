// SPDX-License-Identifier: GPL-3.0-or-later
// 先逐台取两个端点的较小分力，再相加。各台可能在不同时间到达目标。
#include "TiltReach.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace opentriplex
{
namespace
{
bool valid_tilt(double angle) noexcept
{
    return angle >= 0. && angle <= F11_HALF_PI;
}

struct Projection {
    double forward, up;

    double fraction(double tilt) const noexcept
    {
        // Exactly horizontal in body axes at full forward travel.
        if (tilt == F11_HALF_PI)
            return forward;
        return forward * std::sin(tilt) + up * std::cos(tilt);
    }
};

std::optional<Projection> project(const Attitude& q) noexcept
{
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!(norm >= .9999 && norm <= 1.0001))
        return std::nullopt;
    // Body FRD to local NED. A nose-down attitude gives a negative
    // forward projection. Retain the resulting downward thrust component.
    const double forward = 2. * (q.w * q.y - q.x * q.z) / norm;
    const double up = 1. - 2. * (q.x * q.x + q.y * q.y) / norm;
    if (up <= 0.)
        return std::nullopt;
    return Projection{forward, up};
}
} // namespace

std::optional<TiltReach> solve_tilt_reach(const Attitude& attitude,
                                          const StationValues& measured_tilt_rad,
                                          const StationValues& allocated_thrust_n,
                                          double previous_tilt_rad, double proposed_tilt_rad,
                                          double required_up_n) noexcept
{
    const auto axis = project(attitude);
    if (!axis || !valid_tilt(previous_tilt_rad) || !valid_tilt(proposed_tilt_rad) ||
        !(required_up_n >= 0. && required_up_n <= 100000.))
        return std::nullopt;
    StationValues measured{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double thrust = allocated_thrust_n[i];
        if (!valid_tilt(measured_tilt_rad[i]) || !(thrust >= 0. && thrust <= 7000.))
            return std::nullopt;
        measured[i] = axis->fraction(measured_tilt_rad[i]);
    }

    // u(theta) = R cos(theta - peak). With body up projecting positively,
    // the only possible interior extremum on [0, pi/2] is a maximum.
    // Thus each station's worst case is one of its own two endpoints.
    const auto lower_bound_n = [&](double tilt) noexcept {
        const double requested = axis->fraction(tilt);
        double force = 0.;
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            force += allocated_thrust_n[i] * std::min(measured[i], requested);
        return force;
    };
    const double previous = lower_bound_n(previous_tilt_rad);
    const double proposed = lower_bound_n(proposed_tilt_rad);
    const auto result = [&](double angle, double force) noexcept {
        return TiltReach{
            previous, proposed, force, angle, force >= required_up_n, angle < proposed_tilt_rad};
    };
    if (proposed_tilt_rad <= previous_tilt_rad || proposed >= required_up_n)
        return result(proposed_tilt_rad, proposed);

    // Capping by each measured fraction preserves monotonicity on either
    // side of the peak. Both endpoints can fail while an interior angle works.
    const double peak =
        std::clamp(std::atan2(axis->forward, axis->up), previous_tilt_rad, proposed_tilt_rad);
    const double best = lower_bound_n(peak);
    if (best < required_up_n) {
        // Explicitly compare the endpoints as well. A nearly flat maximum
        // can round to the same force as the previously issued command.
        if (previous >= best && previous >= proposed)
            return result(previous_tilt_rad, previous);
        if (proposed > best)
            return result(proposed_tilt_rad, proposed);
        return result(peak, best);
    }

    // When the peak just meets demand and at least one loaded station is
    // command-limited there, every larger angle loses force. In particular,
    // do not mistake cos(small_angle) rounding to 1 for spare tilt authority.
    if (best == required_up_n) {
        const double fraction = axis->fraction(peak);
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            if (allocated_thrust_n[i] > 0. && measured[i] >= fraction)
                return result(peak, best);
    }

    // Search the decreasing branch only. Keep the supported endpoint so
    // rounding cannot admit the first angle below the required force.
    double supported = peak, unsupported = proposed_tilt_rad;
    double force = best;
    for (unsigned i = 0; i < 54; ++i) {
        const double trial = std::midpoint(supported, unsupported);
        const double available = lower_bound_n(trial);
        if (available >= required_up_n) {
            supported = trial;
            force = available;
        } else {
            unsupported = trial;
        }
    }
    return result(supported, force);
}
} // namespace opentriplex
