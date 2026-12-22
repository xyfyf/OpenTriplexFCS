// SPDX-License-Identifier: GPL-3.0-or-later
#include "LaneWindow.hpp"
#include <bit>

namespace opentriplex
{
WindowReport LaneWindow::accept(const SensorFrame& x, const std::array<LaneTiming,lane_count>& timing,
                                const IndependentThrust& ref) noexcept
{
    WindowReport r{};
    auto candidates = x;
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& t = timing[i];
        const auto begin = t.started_us-x.release_us;
        const auto end = t.completed_us-x.release_us;
        if (t.clock_domain >= lane_count)
            return {};
        if (t.frame != x.number || begin > end || end > 4000u || end == begin) {
            candidates.lanes[i].qualified = false;
            r.late |= 1u << i;
        }
        if (candidates.lanes[i].qualified)
            r.present |= 1u << i;
    }
    if (std::popcount(r.present) < 2) {
        r.status = WindowStatus::MissedDeadline;
        return r;
    }
    auto staged = guard_;
    r.guard = staged.inspect(candidates,ref);
    if (!r.guard.accepted()) {
        r.status = WindowStatus::ObservationRejected;
        return r;
    }
    for (unsigned i = 0; i < lane_count; ++i)
        if (r.guard.usable & (1u << i))
            r.domains |= 1u << timing[i].clock_domain;
    // Two correlated votes could form a false majority even if a
    // third independent clock is present. Deny the entire set.
    if (std::popcount(r.domains) != std::popcount(r.guard.usable)) {
        r.status = WindowStatus::SharedClock;
        return r;
    }
    r.status = WindowStatus::Accepted;
    guard_ = staged;
    return r;
}
} // namespace opentriplex
