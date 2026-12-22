// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
// Lumped nodes. Loss is a fraction of electrical input power.
struct ThermalNode {
    double capacity_kj_k{}, cooling_kw_k{}, loss{}, warn_c{}, trip_c{};
    [[nodiscard]] bool valid() const noexcept;
};

struct ThermalProfile {
    ThermalNode battery{550., .60, .025, 55., 65.};
    ThermalNode motor{38., .25, .055, 90., 110.};
    ThermalNode inverter{15., .13, .022, 85., 105.};
    double maximum_kw{2200.};
    [[nodiscard]] bool valid() const noexcept;
};

struct ThermalState {
    double battery_c{}, remaining_kwh{};
    StationValues motor_c{}, inverter_c{};
    double assist_motor_c{25.}, assist_inverter_c{25.}; // per identical drive
};

struct ThermalReport {
    FrameNumber frame{};
    ThermalState state{};
    ThrustLimits limits{};
    double draw_kw{}, available_kw{};
    unsigned trips{}; // 0..5 windings, 6..11 inverters, 12 battery, 13 depletion, 14/15 assist
    bool valid{};
    double assist_limit_n{};
    [[nodiscard]] bool consistent(const ThermalProfile& profile) const noexcept;
};

// Report at frame n describes authority for n, after [n-1,n).
class ThermalNetwork final
{
  public:
    [[nodiscard]] bool start(ThermalProfile profile, ThermalState initial, FrameNumber first) noexcept;
    [[nodiscard]] ThermalReport advance(FrameNumber frame, const Actuators& measured,
                                        double axial_mps, double ambient_c) noexcept;
    // External battery model supplies the end-of-interval stored energy
    // and actual ohmic heat, replacing the default fractional pack loss.
    [[nodiscard]] ThermalReport advance_bus(FrameNumber frame, const Actuators& measured,
            double axial_mps, double ambient_c, double assist_n, double loss_kw,
            double remaining_kwh) noexcept;
    [[nodiscard]] const ThermalReport& current() const noexcept { return report_; }

  private:
    ThermalProfile profile_{};
    ThermalReport report_{};
};
} // namespace opentriplex
