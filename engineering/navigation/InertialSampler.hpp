// SPDX-License-Identifier: GPL-3.0-or-later
// 1 kHz 惯性采样 / Per-lane vibration filtering before 200 Hz control.
// A station speed is measured shaft RPM, never the thrust request.
#pragma once
#include "FlightInputs.hpp"
#include "sensors.h"
#include <array>
#include <optional>

namespace opentriplex
{
inline constexpr unsigned imu_samples_per_frame = 5;
using ImuSubsamples = std::array<ImuData, imu_samples_per_frame - 1>;

struct InertialBlock {
    ImuSubsamples earlier{};
    ImuData last{};
};

enum class InertialFilter { FourPole, TwoPoleWithFoldNotches };

struct VibrationSettings {
    // Zero disables the corresponding order. The example second order
    // is a harmonic, not an assertion about the number of propeller blades.
    std::array<unsigned, 2> orders{1, 2};
    double quality{6.};
    double lowpass_hz{60.};
    double tracking_hz_s{300.};
    Microseconds max_rpm_age_us{50000};
    InertialFilter filter{InertialFilter::FourPole};
    [[nodiscard]] bool valid() const noexcept;
};

struct ShaftSpeed {
    Microseconds sampled_us{};
    double rpm{};
};

inline constexpr unsigned notch_count = F11_STATIONS * 2;
struct VibrationReport {
    // Station bits 0..5 and filter bits (order slot * 6 + station).
    unsigned current_stations{}, expired_stations{}, disabled_orders{};
    unsigned merged_orders{}, tracking_orders{}, fading_orders{};
    std::array<double, notch_count> center_hz{};
    std::array<double, notch_count> depth{};
    unsigned collected{};
    Microseconds last_us{};
};

// Small-signal response with the current coefficients frozen. At a notch
// zero the phase and group delay are undefined. Values omit the sensor,
// bus, scheduling, navigation and actuator dynamics.
struct FrequencyResponse {
    double gain{}, phase_rad{}, group_delay_us{};
    bool phase_defined{};
};

class InertialSampler final
{
  public:
    static constexpr Microseconds sample_period_us = 1000;
    static constexpr double min_notch_hz = 15.;
    static constexpr double max_notch_hz = 400.;
    static constexpr unsigned fade_samples = 25;

    [[nodiscard]] bool start(const VibrationSettings& settings) noexcept;
    // Same clock as the IMU. Reject repeated or future observations.
    [[nodiscard]] SResult observe(unsigned station, ShaftSpeed speed,
                                  Microseconds received_us) noexcept;
    // Input has already been calibrated and rotated into body FRD.
    // S_WAIT means a valid prefix. Only S_OK writes the full block.
    [[nodiscard]] SResult push(const ImuData& sample, InertialBlock& block) noexcept;
    [[nodiscard]] const VibrationReport& report() const noexcept { return report_; }
    [[nodiscard]] std::optional<FrequencyResponse> response(double hz) const noexcept;
    // A missed or bad sample invalidates all partial data and filter memory.
    void discard() noexcept;
    void reset() noexcept;

  private:
    using Channels = std::array<double, 6>;
    struct Coefficients {
        double b0{}, b1{}, b2{}, a1{}, a2{};
    };
    struct Biquad {
        Coefficients coefficients{};
        Channels x1{}, x2{}, y1{}, y2{};
        bool primed{};
        void filter(Channels& values, double depth) noexcept;
    };
    struct Notch {
        Biquad section{};
        double center_hz{};
        unsigned depth{};
    };
    struct Tachometer {
        ShaftSpeed speed{};
        Microseconds received_us{};
        bool valid{};
    };

    static Coefficients lowpass(double hz, double quality) noexcept;
    static Coefficients notch(double hz, double quality) noexcept;
    void retune(Notch& filter, double target) const noexcept;
    void update_frequencies(Microseconds now) noexcept;
    [[nodiscard]] bool filter(const ImuData& raw, ImuData& result) noexcept;

    VibrationSettings settings_{};
    std::array<Tachometer, F11_STATIONS> tachometers_{};
    std::array<Notch, notch_count> filters_{};
    std::array<Biquad, 3> fixed_{};
    unsigned fixed_count_{};
    VibrationReport report_{};
    ImuSubsamples earlier_{};
    Microseconds last_us_{};
    unsigned used_{}, expired_{};
    bool ready_{}, timed_{};
};
} // namespace opentriplex
