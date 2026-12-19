// SPDX-License-Identifier: GPL-3.0-or-later
// 三轴角速度调度 / Blend rotor, transfer and wing rate coefficients.
#pragma once
#include "rate_schedule.h"

namespace opentriplex
{
struct RateOperatingPoint {
    uint32_t frame{};
    double density_kg_m3{}, axial_mps{}, minimum_tilt_rad{}, wing_support{};
    double roll_weight{}, pitch_weight{}, yaw_weight{};
    bool hold{}, gap{}; // protection request and lane-local observation gap
    bool repeated_readback{};
};

// Research example only. These coefficients have no hardware tuning,
// flight validation or airworthiness approval. Activation is opt-in.
inline constexpr OtRateSchedule example_rate_schedule{
    .start_pa = 500.,
    .full_pa = 2000.,
    .rise_per_s = .75,
    .fall_per_s = 1.25,
    .rotor = {.axis = {{10., 3.2, .075, .045, 12.},
                       {10., 3.2, .075, .045, 12.},
                       {1.8, .32, .030, .008, 8.}}},
    .transfer = {.axis = {{9.6, 2.9, .070, .042, 12.},
                          {9.8, 3.0, .071, .043, 12.},
                          {2.5, .30, .028, .009, 9.}}},
    .wing = {.axis = {{9.0, 2.6, .065, .040, 11.},
                      {9.5, 2.8, .068, .041, 11.},
                      {3.2, .28, .025, .010, 10.}}}};

// Either all zero, or 100 <= start <= full-100, full <= 5000 Pa, rates
// in [0.1, 2] per second and nine individually valid gain sets.
[[nodiscard]] bool valid_rate_schedule(const OtRateSchedule& schedule) noexcept;
// Inactive means all zero. Active weights are in [0,1], including frame zero.
[[nodiscard]] bool valid_rate_history(const OtRateHistory& history) noexcept;
[[nodiscard]] bool same_rate_history(const OtRateHistory& left,
                                     const OtRateHistory& right) noexcept;
[[nodiscard]] bool same_rate_schedule_report(const OtRateScheduleReport& left,
                                             const OtRateScheduleReport& right) noexcept;

// Disabled requires an empty history and produces a zero report. Enabled
// inputs use density [0.7,1.5], axial speed [0,100], minimum measured tilt
// [0,pi/2], support [-1,2] and axis authority [0,1]. First use starts at
// measured availability, or zero when held. Thereafter only one 5 ms step
// is allowed. A local gap or repeated actuator readback holds growth without
// resetting the shared origin. Fresh air data can still lower the weight.
// A skipped publication additionally flags RESET. Repeated, stale and
// half-range-ambiguous frame numbers fail. Failure never changes the report.
[[nodiscard]] bool schedule_rates(const OtRateSchedule& schedule, const OtRateHistory& before,
                                  const RateOperatingPoint& point,
                                  OtRateScheduleReport& report) noexcept;
} // namespace opentriplex
