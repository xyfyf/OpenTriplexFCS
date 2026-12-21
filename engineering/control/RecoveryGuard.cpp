// SPDX-License-Identifier: GPL-3.0-or-later
#include "RecoveryGuard.hpp"
#include <algorithm>
#include <bit>
#include <cmath>

namespace opentriplex
{
namespace
{
bool compatible(const LaneSample& a, const LaneSample& b) noexcept
{
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (std::abs(a.measured.thrust_newtons[j]-b.measured.thrust_newtons[j]) > 35. ||
            std::abs(a.measured.tilt_radians[j]-b.measured.tilt_radians[j]) > .005)
            return false;
    for (unsigned j = 0; j < F11_SURFACES; ++j)
        if (std::abs(a.measured.surface_radians[j]-b.measured.surface_radians[j]) > .005)
            return false;
    const auto& x = a.navigation;
    const auto& y = b.navigation;
    return std::abs(x.position_m.north-y.position_m.north) <= .35 &&
           std::abs(x.position_m.east-y.position_m.east) <= .35 &&
           std::abs(x.position_m.down-y.position_m.down) <= .25 &&
           std::abs(x.velocity_mps.down-y.velocity_mps.down) <= .2 &&
           std::abs(a.air.axial_speed_mps-b.air.axial_speed_mps) <= 1.;
}
} // namespace

GuardReport screen_recovery(const SensorFrame& x, const IndependentThrust& reference) noexcept
{
    GuardReport r{};
    if (reference.frame != x.number || reference.time_us != x.release_us)
        return r;
    for (double value : reference.newtons)
        if (!(value >= 0. && value <= 7000.))
            return r;
    unsigned good{};
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& s = x.lanes[i];
        const auto& n = s.navigation;
        if (!s.qualified || s.frame != x.number || s.readback_time_us != x.release_us ||
            n.time_us != x.release_us || s.air.time_us != x.release_us || !n.clearance ||
            n.clearance->time_us != x.release_us || !s.measured.within_limits())
            continue;
        const unsigned bit = 1u << i;
        if (!(n.clearance->vertical_m >= 0. &&
              std::abs(n.position_m.down+n.clearance->vertical_m) <= .35))
            r.height_conflict |= bit;
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            if (std::abs(reference.newtons[j]-s.measured.thrust_newtons[j]) >
                    std::max(35., .08*reference.newtons[j])) {
                r.drive_conflict |= bit;
                r.suspect_stations |= 1u << j;
            }
        if (!((r.height_conflict | r.drive_conflict) & bit))
            good |= bit;
    }
    if (std::popcount(r.height_conflict) >= 2 || std::popcount(r.drive_conflict) >= 2) {
        r.status = GuardStatus::CommonDisagreement;
        return r;
    }
    unsigned edges{}, mask{};
    for (unsigned i = 0; i < lane_count; ++i)
        for (unsigned j = i+1; j < lane_count; ++j) {
            const unsigned pair = (1u<<i) | (1u<<j);
            if ((good & pair) == pair && compatible(x.lanes[i], x.lanes[j])) {
                mask |= pair;
                ++edges;
            }
        }
    if (edges == 1u || edges == 3u) {
        r.usable = mask;
        r.status = GuardStatus::Accepted;
    } else
        r.status = edges ? GuardStatus::Ambiguous : GuardStatus::NoPair;
    return r;
}
GuardReport DriftGuard::inspect(const SensorFrame& x, const IndependentThrust& ref) noexcept
{
    if (started_ && (x.number != next_ || x.release_us != release_))
        return {};
    auto copy = x;
    auto bias = bias_;
    unsigned lanes{}, drives{};
    for (unsigned i = 0; i < lane_count; ++i) {
        auto& s = copy.lanes[i];
        if (!s.qualified || s.frame != x.number || s.readback_time_us != x.release_us ||
            !s.measured.within_limits()) {
            bias[i] = {};
            continue;
        }
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            const double error = s.measured.thrust_newtons[j]-ref.newtons[j];
            auto& mean = bias[i][j];
            mean += .05*(error-mean);
            if (std::abs(mean) > std::max(15., .02*ref.newtons[j])) {
                s.qualified = false;
                lanes |= 1u << i;
                drives |= 1u << j;
            }
        }
    }
    auto r = screen_recovery(copy,ref);
    if (r.status == GuardStatus::Invalid)
        return r;
    r.drive_conflict |= lanes;
    r.suspect_stations |= drives;
    if (std::popcount(r.drive_conflict) >= 2)
        r.status = GuardStatus::CommonDisagreement;
    if (r.accepted()) {
        bias_ = bias;
        next_ = x.number+1u;
        release_ = x.release_us+5000u;
        started_ = true;
    }
    return r;
}
} // namespace opentriplex
