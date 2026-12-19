// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightController.hpp"
#include <array>

namespace opentriplex
{

constexpr unsigned zone_count = 4;
using ZoneValues = std::array<double, zone_count>;

// A zone may exceed its continuous rating only while its finite excess
// energy allowance lasts. Zero allowance disables that operating region.
// Values must be supplied by the application. No aircraft ratings implied.
struct ZoneRating {
    double continuous_kw{};
    double peak_kw{};
    double capacity_kj{};
    double initial_credit_kj{};
    double recharge_fraction{};
};

struct PowerConfiguration {
    std::array<ZoneRating, zone_count> zones{};
    unsigned layout{}; // winding pairs in f11_feed_id()
};

// This observation must be fresh for the publication interval. Its source
// is outside the controller. Each ceiling is the available electrical
// power after other loads and reserves have already been subtracted.
struct PowerAvailability {
    ZoneValues available_kw{};
    unsigned powered_mask{};
    double axial_speed_upper_mps{};
    // Optional independent ceiling for each next command, for example
    // an inverter limit. Not a substitute for measured thrust feedback.
    std::optional<ThrustLimits> stations{};
};

enum class PowerStatus {
    Unconfigured,
    InvalidTime,
    InvalidAvailability,
    UnpoweredZone,
    InvalidCommand,
    InvalidFeedback,
    AirspeedConflict,
    InstantaneousLimit,
    EnergyLimit,
    Allowed,
    InvalidStationLimits,
    StationLimit,
    NoReachableCommand,
    MissingStationLimits
};

struct PowerReport {
    PowerStatus status{PowerStatus::Unconfigured};
    unsigned limited_zones{};
    ZoneValues required_kw{}, headroom_kw{}, credit_kj{}, projected_credit_kj{};
    unsigned limited_stations{};
    [[nodiscard]] bool allowed() const noexcept { return status == PowerStatus::Allowed; }
};

// Absolute microsecond readings on the same modular clock. The proposed
// vector could be published anywhere in [opens, closes) and must be
// supportable up to the next cycle's closing time.
struct PowerWindow {
    Microseconds opens_us{}, closes_us{}, next_closes_us{};
};

struct PowerReadbacks {
    unsigned usable_lanes{};
    std::array<Actuators, lane_count> measured{};
};

struct PowerPlan {
    PowerStatus status{PowerStatus::Unconfigured};
    unsigned limited_zones{}, energy_zones{}, capped_stations{};
    ZoneValues baseline_kw{}, allowed_kw{}, upper_kw{};
    // Upper limits only. These are never commands or measured values.
    ThrustLimits limits{};
    [[nodiscard]] bool feasible() const noexcept { return status == PowerStatus::Allowed; }
};

// The calculation uses a synthetic load model. It does not estimate pack
// state of charge or winding temperature. Copy the complete object for
// tentative use, and commit only with the command that was actually released.
class PowerBudget final
{
  public:
    [[nodiscard]] bool start(const PowerConfiguration& limits, const Actuators& previous,
                             Microseconds initial_us) noexcept;
    // Pure preview. Repeated calls cannot spend or recharge burst credit.
    [[nodiscard]] PowerPlan plan(const PowerReadbacks& readbacks, const PowerAvailability& supply,
                                 PowerWindow window) const noexcept;
    [[nodiscard]] PowerReport admit(const SensorFrame& estimates, const FlightOutput& proposal,
                                    const PowerAvailability& supply, Microseconds now_us,
                                    Microseconds next_deadline_us) noexcept;
    [[nodiscard]] const ZoneValues& credit_kj() const noexcept { return credit_; }

  private:
    PowerConfiguration limits_{};
    Actuators previous_{};
    ZoneValues credit_{}, previous_kw_{};
    Microseconds last_us_{};
    bool started_{}, released_{};
};
} // namespace opentriplex
