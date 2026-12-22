// SPDX-License-Identifier: GPL-3.0-or-later
#include "RateRecovery.hpp"

namespace opentriplex
{
bool RateRecovery::start(Configuration type, const F11Actuators& previous, uint32_t frame,
                         std::array<double, 3> inertia, ActuatorResponse response,
                         std::array<double, 3> gains) noexcept
{
    for (double gain : gains)
        if (!(gain >= 1. && gain <= 20.))
            return false;
    for (double value : inertia)
        if (!(value >= 1. && value <= 1.e6))
            return false;
    for (unsigned i = 0; i < 3u; ++i)
        if (inertia[i] > inertia[(i + 1u) % 3u] + inertia[(i + 2u) % 3u])
            return false;
    if (!allocator_.start(type, previous, frame, response))
        return false;
    inertia_ = inertia;
    gains_ = gains;
    active_ = true;
    return true;
}

PreviewStatus RateRecovery::step(const RateFrame& x, RecoveryPreview& out) noexcept
{
    out = {};
    if (!active_)
        return PreviewStatus::InvalidInput;
    auto staged = history_;
    auto allocator = allocator_;
    RecoveryFrame frame{.frame = x.frame, .limits = x.limits};
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& input = x.lane[i];
        if (!input.fresh || input.frame != x.frame)
            continue;
        const auto& omega = input.sense.nav.omega;
        double acceleration[3]{}, moment[3]{};
        ot_rate_frame(&staged[i], x.frame);
        if (!ot_rate_step(&staged[i], OT_CONVERSION_RATE, input.target_rad_s.data(),
                          omega, gains_.data(), acceleration))
            continue;
        for (unsigned j = 0; j < 3u; ++j) {
            const unsigned a = (j + 1u) % 3u, b = (j + 2u) % 3u;
            moment[j] = inertia_[j] * acceleration[j] +
                        (inertia_[b] - inertia_[a]) * omega[a] * omega[b];
        }
        frame.lane[i] = {x.frame, true, input.sense,
                         {input.forward_n, input.up_n, moment[0], moment[1], moment[2]},
                         input.return_tilt_rad, input.assist_support};
    }

    RecoveryPreview preview{};
    const auto status = allocator.step(frame, preview);
    if (status != PreviewStatus::Transient && status != PreviewStatus::Settled &&
        status != PreviewStatus::SupportShortfall)
        return status;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(preview.voters & (1u << i))) {
            staged[i] = history_[i];
            continue;
        }
        // Apply the selected command's signed shortfall on each lane.
        // A tail stop constrains pitch only with all axes horizontal.
        // Vertical stations can still change pitch through thrust.
        const auto& r = preview.reviews[i];
        const auto& e = r.predicted_error;
        const double missing[] = {e.roll_nm / inertia_[0], e.pitch_nm / inertia_[1],
                                  e.yaw_nm / inertia_[2]};
        bool horizontal = true;
        for (double tilt : x.lane[i].sense.feedback.tilt)
            horizontal = horizontal && tilt == F11_HALF_PI;
        if (!ot_rate_feedback_limited(&staged[i], missing,
                horizontal && r.reserve.nose_down_nm <= 1.e-6 ? 2u : 0u,
                horizontal && r.reserve.nose_up_nm <= 1.e-6 ? 2u : 0u))
            return PreviewStatus::Unverified;
    }
    history_ = staged;
    allocator_ = allocator;
    out = preview;
    return status;
}
} // namespace opentriplex
