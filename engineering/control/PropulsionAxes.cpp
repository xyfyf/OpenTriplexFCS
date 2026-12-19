// SPDX-License-Identifier: GPL-3.0-or-later
#include "PropulsionAxes.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace opentriplex
{
namespace
{
struct Direction {
    double along, right, up;
};

bool unit_axis(double along, double right, double up)
{
    // The API also accepts caller-constructed axes. Never let a malformed
    // cosine triple amplify a thrust measurement or hide behind zero thrust.
    constexpr double tolerance = 64. * std::numeric_limits<double>::epsilon();
    const double squared = along * along + right * right + up * up;
    return std::abs(squared - 1.) <= tolerance;
}
} // namespace

std::optional<PropulsionAxes> propulsion_axes(const Attitude& q, const StationValues& tilt_rad,
                                              double course_rad) noexcept
{
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!(norm >= .9999 && norm <= 1.0001 && std::abs(course_rad) <= std::numbers::pi))
        return std::nullopt;

    // 航迹方位和机头朝向分开处理。风偏已经体现在姿态相对航迹的夹角中。
    // Project horizontal NED components into the course frame. Heading
    // already includes the crab angle, so no extra wind rotation is needed.
    const double c = std::cos(course_rad), s = std::sin(course_rad);
    const auto track = [c, s](double north, double east, double up) {
        return Direction{north * c + east * s, east * c - north * s, up};
    };

    // First and negated third columns of the body-to-NED rotation.
    // Divide quadratic terms by |q|^2 to normalize without extracting
    // Euler angles. The vertical components use positive local up.
    const auto forward =
        track(1. - 2. * (q.y * q.y + q.z * q.z) / norm, 2. * (q.x * q.y + q.w * q.z) / norm,
              2. * (q.w * q.y - q.x * q.z) / norm);
    const auto upward =
        track(-2. * (q.x * q.z + q.w * q.y) / norm, 2. * (q.w * q.x - q.y * q.z) / norm,
              1. - 2. * (q.x * q.x + q.y * q.y) / norm);
    if (upward.up <= 0.)
        return std::nullopt;

    PropulsionAxes axes{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double tilt = tilt_rad[i];
        if (!(tilt >= 0. && tilt <= F11_HALF_PI))
            return std::nullopt;
        // Each station has its own measured tilt, even during a common
        // command. Local up may be negative with a nose-down attitude.
        const double f = std::sin(tilt), u = tilt == F11_HALF_PI ? 0. : std::cos(tilt);
        // A projection exactly on an axis can round one unit past 1.
        // Keep the closed direction-cosine interval used by the support solver.
        axes.along[i] = std::clamp(forward.along * f + upward.along * u, -1., 1.);
        axes.right[i] = std::clamp(forward.right * f + upward.right * u, -1., 1.);
        axes.up[i] = std::clamp(forward.up * f + upward.up * u, -1., 1.);
    }
    return axes;
}

std::optional<ResolvedForce> resolve_thrust(const PropulsionAxes& axes,
                                            const StationValues& thrust_n) noexcept
{
    ResolvedForce force{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double thrust = thrust_n[i];
        if (!(thrust >= 0. && thrust <= 7000.) ||
            !unit_axis(axes.along[i], axes.right[i], axes.up[i]))
            return std::nullopt;
        force.along_n += thrust * axes.along[i];
        force.right_n += thrust * axes.right[i];
        force.up_n += thrust * axes.up[i];
    }
    return force;
}
} // namespace opentriplex
