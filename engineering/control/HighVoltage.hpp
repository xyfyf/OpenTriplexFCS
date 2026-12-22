// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
// Four identical parallel strings with individually latched contactors.
// OCV is linear in charge for this example. Resistance is per string.
struct PackModel {
    double empty_v{680.}, full_v{840.}, cutoff_v{625.}, resistance_ohm{.044};
    double string_ah{45.}, string_limit_a{800.};
    [[nodiscard]] bool valid() const noexcept;
};

struct BusState {
    FrameNumber frame{};
    unsigned open_mask{};
    double soc{}, open_v{}, resistance_ohm{}, limit_kw{}, energy_kwh{};
    bool valid{};
};

struct BusInterval {
    BusState next{};
    double terminal_v{}, current_a{}, loss_kw{}, output_kw{};
};

// State is at the start of the frame. Isolation takes effect before
// loads. No reconnection or state changes on invalid requests.
class HighVoltage final
{
  public:
    [[nodiscard]] bool start(PackModel model, double soc, FrameNumber first) noexcept;
    [[nodiscard]] BusState isolate(FrameNumber frame, unsigned open_mask) noexcept;
    [[nodiscard]] const BusState& current() const noexcept { return state_; }
    [[nodiscard]] BusInterval draw(FrameNumber frame, double kw) noexcept;
  private:
    PackModel model_{};
    BusState state_{};
};
} // namespace opentriplex
