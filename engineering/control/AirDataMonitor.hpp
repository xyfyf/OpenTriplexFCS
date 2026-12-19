// SPDX-License-Identifier: GPL-3.0-or-later
// Air-data checks run before route or authority decisions. A pair must
// agree on a complete set of quantities from the same two lanes.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
enum class AirStatus { NotEvaluated, InsufficientData, Disagreement, AmbiguousPair, Accepted };

// Bit fields in AirLaneReport::reasons and AirReport::pair_issues.
// Pair diagnostics are separate from local sensor faults.
enum class AirIssue : unsigned {
    InvalidInput = 1u,
    ChangedPressureSample = 2u,
    ChangedLoadSample = 4u,
    AxialResidual = 8u,
    VerticalForceResidual = 16u,
    Speed = 32u,
    Density = 64u,
    DynamicPressure = 128u,
    HorizontalWind = 256u,
    VerticalWind = 512u,
    WingLoad = 1024u
};

struct AirLaneReport {
    unsigned reasons{};
    double axial_reference_mps{}, axial_residual_mps{}, dynamic_pressure_pa{};
    bool force_checked{};
    double imu_support_g{}, measured_support_g{}, force_residual_g{};
    unsigned same_direction_samples{};

    [[nodiscard]] bool has(AirIssue issue) const noexcept
    {
        return (reasons & static_cast<unsigned>(issue)) != 0u;
    }
};

struct AirReport {
    AirStatus status{AirStatus::NotEvaluated};
    // Admitted by the time gate, locally credible and usable by control.
    unsigned timed_lanes{}, credible_lanes{}, usable_lanes{};
    std::array<AirLaneReport, lane_count> lanes{};
    // Row i, column j. Consult compared_lanes[i] before using a zero.
    std::array<unsigned, lane_count> compared_lanes{};
    std::array<std::array<unsigned, lane_count>, lane_count> pair_issues{};
    [[nodiscard]] bool accepted() const noexcept { return status == AirStatus::Accepted; }
};

class AirDataMonitor final
{
    friend class FlightController;

    struct History {
        bool have_sample{};
        Microseconds pressure_us{}, readback_us{};
        double speed_mps{}, density_kg_m3{}, support{};
        int direction{};
        unsigned samples{};
    };

    // Called on a value copy. Commit only with the rest of the controller.
    [[nodiscard]] AirReport inspect(const SensorFrame& frame, const Aircraft& aircraft,
                                    unsigned timed, unsigned isolated) noexcept;
    [[nodiscard]] AirLaneReport screen(const LaneSample& lane, double mass_kg,
                                       History& history) const noexcept;
    std::array<History, lane_count> history_{};
};
} // namespace opentriplex
