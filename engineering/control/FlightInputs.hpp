// SPDX-License-Identifier: GPL-3.0-or-later
// Public boundary for one complete frame. SI units, local NED, body FRD.
// Time values are readings from a common modular microsecond clock.
#pragma once
#include "pilot11.h"
#include <array>
#include <cstdint>
#include <optional>

namespace opentriplex
{

using Microseconds = std::uint32_t;
using FrameNumber = std::uint32_t;
constexpr unsigned lane_count = 3;

struct NorthEastDown {
    double north{}, east{}, down{};
};

struct BodyAxes {
    double forward{}, right{}, down{};
};

struct Attitude {
    double w{1.0}, x{}, y{}, z{}; // unit quaternion from body to local NED
};

struct Actuators {
    std::array<double, F11_STATIONS> thrust_newtons{};
    std::array<double, F11_STATIONS> tilt_radians{};
    std::array<double, F11_SURFACES> surface_radians{};

    // Shared numeric and travel limits for commands and measured feedback.
    // Agreement, freshness and allowed movement require separate checks.
    [[nodiscard]] bool within_limits() const noexcept;
    [[nodiscard]] bool valid_command() const noexcept;

    // 仅用于相邻两帧的指令。实测角度允许各站不同。
    // Check one 5 ms command step. Feedback can have unequal tilt angles.
    [[nodiscard]] bool follows(const Actuators& previous, unsigned mode) const noexcept;
};

struct Aircraft {
    double mass_kg{};
    BodyAxes center_of_gravity_m{};
};

using StationValues = std::array<double, F11_STATIONS>;

// Command authority for one frame. A previous command above a newly
// reduced ceiling still has to respect the ordinary downward slew.
struct ThrustLimits {
    StationValues upper_n{};
    [[nodiscard]] static ThrustLimits uniform(double maximum_n) noexcept;
    [[nodiscard]] bool valid() const noexcept;
    [[nodiscard]] bool reachable_from(const Actuators& previous) const noexcept;
    [[nodiscard]] unsigned exceeded_by(const Actuators& command) const noexcept;
    [[nodiscard]] unsigned binding_at(const Actuators& command) const noexcept;
    [[nodiscard]] F11ThrustLimits encode() const noexcept;
};

struct GroundClearance {
    Microseconds time_us{};
    double vertical_m{}; // positive above a locally level surface
};

struct Navigation {
    Microseconds time_us{};
    NorthEastDown position_m{};
    NorthEastDown velocity_mps{};
    Attitude attitude{};
    BodyAxes angular_rate_rad_s{};
    // Bias-corrected accelerometer at the navigation epoch, in body FRD.
    // At rest and level this is [0, 0, -g]. The sensor-input API supplies
    // this observation. An external estimator may explicitly omit it.
    std::optional<BodyAxes> specific_force_mps2{};
    std::optional<GroundClearance> clearance{};
};

struct AirData {
    Microseconds time_us{};
    double axial_speed_mps{};
    double density_kg_m3{};
    double wing_support_fraction{}; // at readback_time_us, 1 means weight
    NorthEastDown wind_mps{};
    // Independent acquisition time, never the pitot or controller epoch.
    std::optional<Microseconds> wind_time_us{};
};

// A qualified sample is a caller assertion. Range, freshness
// and cross-channel checks still run. A common bias can pass all three.
struct LaneSample {
    bool qualified{};
    FrameNumber frame{};
    Navigation navigation{};
    AirData air{};
    Microseconds readback_time_us{};
    Actuators measured{};
    // Qualified maximum motor winding temperature at readback_time_us.
    std::optional<double> hottest_winding_c{};
};

enum class LateralMode : unsigned {
    Route = OT_LNAV,
    Track = OT_TRACK_SELECT,
    Heading = OT_HEADING_SELECT
};
enum class VerticalMode : unsigned {
    Profile = OT_VNAV,
    Altitude = OT_ALTITUDE_SELECT,
    VerticalSpeed = OT_VERTICAL_SPEED
};
enum class SpeedMode : unsigned {
    Plan = OT_PLAN_SPEED,
    Ground = OT_GROUND_SPEED,
    TrueAir = OT_TRUE_AIRSPEED
};

// Renew selections at least every 40 frames. A default selection resumes
// the route. Vertical speed always includes an altitude to capture.
struct SelectedModes {
    FrameNumber issued_frame{};
    LateralMode lateral{LateralMode::Route};
    VerticalMode vertical{VerticalMode::Profile};
    SpeedMode speed{SpeedMode::Plan};
    double angle_rad{};
    double height_m{};
    double vertical_mps{};
    double speed_mps{};
};

enum class RotorAction : unsigned { Hold, Climb, Depart, Descend, GoAround };

// Fresh intent for an optional airborne departure or arrival procedure.
// Hold is the default. Release commands must be issued after stabilization.
struct RotorCommand {
    FrameNumber issued_frame{};
    RotorAction action{RotorAction::Hold};
};

struct SensorFrame {
    FrameNumber number{};
    Microseconds release_us{};
    std::array<LaneSample, lane_count> lanes{};
    bool request_return{}; // latched on acceptance, not a landing command
    SelectedModes selection{};
    RotorCommand rotor{};
    std::optional<ThrustLimits> thrust_limits{};
};

} // namespace opentriplex
