// SPDX-License-Identifier: GPL-3.0-or-later
// Measured operating limits for the six-tilt host model. SI except g and deg C.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
struct EnvelopePoint {
    double equivalent_axial_mps{}, min_tilt_rad{}, max_tilt_rad{};
    double min_load_g{}, max_load_g{};
};

struct MassStation {
    double mass_kg{}, aft_m{}, forward_m{}, lateral_m{}, vertical_m{};
};

struct EnvelopeProfile {
    // Piecewise linear bounds. The endpoints are hard limits, no extrapolation.
    std::array<EnvelopePoint, 5> speed{};
    std::array<MassStation, 2> loading{};
    double load_buffer_g{}, warn_c{}, trip_c{};
    bool require_temperature{};

    [[nodiscard]] bool valid() const noexcept;
    [[nodiscard]] bool admits(const Aircraft& aircraft) const noexcept;
};

// Illustrative inputs, never aircraft limitations or certification data.
inline constexpr EnvelopeProfile example_envelope{
    {{{0., 0., .55, -.3, 1.60}, {25., 0., .70, -.3, 1.60},
      {40., .15, 1.25, -.3, 1.50}, {55., .55, F11_HALF_PI, -.2, 1.45},
      {80., .95, F11_HALF_PI, 0., 1.25}}},
    {{{1600., -.30, .30, .25, .25}, {3000., -.18, .20, .15, .20}}},
    .10, 90., 110., true};

enum EnvelopeReason : unsigned {
    LoadCaution = 1u, ThermalCaution = 2u, PowerConstrained = 4u,
    OutsideSpeed = 8u, OutsideTilt = 16u, OutsideLoad = 32u, ThermalTrip = 64u,
    MissingObservation = 128u, NoIntersection = 256u, InvalidProfile = 512u,
    OutsideLoading = 1024u, CommandOutside = 2048u, AwaitingClearance = 4096u
};

struct LaneEnvelope {
    unsigned reasons{};
    double equivalent_axial_mps{}, normal_g{}, lower_margin_g{}, upper_margin_g{};
    double min_tilt_rad{}, max_tilt_rad{}, max_load_g{};
    std::optional<double> hottest_winding_c{};
    bool operator==(const LaneEnvelope&) const = default;
};

struct EnvelopeReport {
    unsigned lanes{}, reasons{}, limiting_lanes{}, constrained_stations{};
    std::array<LaneEnvelope, lane_count> lane{};
    std::array<unsigned, lane_count> clear_samples{};
    double min_tilt_rad{}, max_tilt_rad{}, positive_load_g{}, thrust_available_n{};
    bool operator==(const EnvelopeReport&) const = default;
    [[nodiscard]] bool allowed() const noexcept;
    [[nodiscard]] bool hold() const noexcept;
    [[nodiscard]] OtEnvelopeLimits limits() const noexcept;
};

// The caller supplies the mask of time-qualified, air-data-compatible lanes.
// A measured violation cannot be voted away. Rejected frames carry reasons.
[[nodiscard]] EnvelopeReport assess_envelope(const EnvelopeProfile& profile, const Aircraft& aircraft,
                                              const SensorFrame& frame, unsigned lanes,
                                              const Actuators& previous) noexcept;
} // namespace opentriplex
