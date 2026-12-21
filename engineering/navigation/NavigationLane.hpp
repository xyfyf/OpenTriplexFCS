// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightController.hpp"
#include "SensorAcquisition.hpp"
#include "eskf.h"
#include <array>

namespace opentriplex
{

enum class ImuSchedule { OnePerFrame, FiveAt1kHz };

// An explicit alignment is necessary. Coordinates, quaternion and velocity
// describe this lane at the instant before the first IMU measurement.
struct Alignment {
    NavOrigin reference{};
    Navigation initial{};
    NorthEastDown wind_mps{};
    ImuSchedule imu_schedule{ImuSchedule::OnePerFrame};
};

// Aerodynamic support and measured actuator positions come from independent
// instruments. They cannot be synthesized from the last actuator command.
struct AirframeFeedback {
    bool qualified{};
    Microseconds time_us{};
    Actuators measured{};
    double wing_support_fraction{};
    double wind_down_mps{};
    // Optional independent wind source. Required by the 22-state layout.
    std::optional<NorthEastDown> external_wind_mps{};
    std::optional<Microseconds> external_wind_time_us{};
    std::optional<double> hottest_winding_c{};
};

struct LaneObservations {
    Measurements sensors{};
    AirframeFeedback feedback{};
};

enum class NavigationHealth {
    Unaligned,
    MissingImu,
    InvalidEpoch,
    InvalidImu,
    FilterFailure,
    WaitingForAids,
    AirDataUnavailable,
    FeedbackUnavailable,
    Ready
};

struct NavigationReport {
    NavigationHealth health{NavigationHealth::Unaligned};
    unsigned inserted{}, late{}, duplicates{}, unaligned{}, rejected{};
    unsigned corrected_steps{};
    unsigned inertial_samples{}, replayed_inertial_samples{};
    unsigned missing_aids{};
    std::array<unsigned, EKF_GROUPS> reason{};
    // Conservative age at release_us. Unavailable observations report UINT32_MAX.
    std::array<Microseconds, EKF_GROUPS> age_us{};
    Microseconds gnss_alignment_us{};
    bool advanced{};
};

// Bounded, chronological reprocessing for instruments with different
// conversion delays. One base snapshot, the live solution and six epochs.
// No heap, wall clock, plant state, device handles or truth input.
class NavigationLane final
{
  public:
    static constexpr unsigned window_size = 6;
    static constexpr Microseconds observation_limit_us = 25000;
    static constexpr Microseconds gnss_alignment_limit_us = 2500;
    static constexpr Microseconds barometer_limit_us = 100000;
    static constexpr Microseconds magnetic_limit_us = 250000;
    static constexpr Microseconds gnss_limit_us = 300000;

    [[nodiscard]] bool align(const Alignment& initial) noexcept;
    [[nodiscard]] NavigationReport update(FrameNumber frame, Microseconds release_us,
                                          const LaneObservations& input,
                                          LaneSample& output) noexcept;
    [[nodiscard]] const EkfState& estimate() const noexcept { return current_.filter; }

  private:
    // The direct airspeed and observation ages must follow the same
    // chronology as the filter, including delayed corrections.
    struct Epoch {
        EkfInput last{};
        std::optional<ImuSubsamples> earlier{};
    };
    struct Checkpoint {
        EkfState filter{};
        std::optional<PitotReading> pitot{};
        std::optional<GroundClearance> clearance{};
        std::array<Microseconds, EKF_GROUPS> age_us{};

        [[nodiscard]] bool advance(const Epoch& epoch) noexcept;
    };

    using History = std::array<Epoch, window_size>;
    [[nodiscard]] bool append(const Measurements& data, Microseconds release,
                              NavigationReport& report) noexcept;
    [[nodiscard]] bool air_data(const AirframeFeedback& feedback, Microseconds release,
                                AirData& output) const noexcept;

    Checkpoint base_{}, current_{};
    History history_{};
    ImuSchedule imu_schedule_{ImuSchedule::OnePerFrame};
    unsigned used_{};
};

} // namespace opentriplex
