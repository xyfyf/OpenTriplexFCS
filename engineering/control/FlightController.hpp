// SPDX-License-Identifier: GPL-3.0-or-later
// Start here. One object owns three input histories, route cursors and
// control states. Each lane's navigation estimate comes from the caller.
#pragma once
#include "pilot11.h"
#include <array>
#include <cstdint>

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
};

struct Aircraft {
    double mass_kg{};
    BodyAxes center_of_gravity_m{};
};

struct Navigation {
    Microseconds time_us{};
    NorthEastDown position_m{};
    NorthEastDown velocity_mps{};
    Attitude attitude{};
    BodyAxes angular_rate_rad_s{};
};

struct AirData {
    Microseconds time_us{};
    double axial_speed_mps{};
    double density_kg_m3{};
    double wing_support_fraction{}; // 1 means vertical aero load equals weight
    NorthEastDown wind_mps{};
};

// A qualified sample is a caller assertion. Local range and freshness
// checks still run. Shared biases are not detectable by timestamp checks.
struct LaneSample {
    bool qualified{};
    FrameNumber frame{};
    Navigation navigation{};
    AirData air{};
    Microseconds readback_time_us{};
    Actuators measured{};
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

struct SensorFrame {
    FrameNumber number{};
    Microseconds release_us{};
    std::array<LaneSample, lane_count> lanes{};
    bool request_return{}; // latched on acceptance, not a landing command
    SelectedModes selection{};
};

struct Waypoint {
    double north_m{}, east_m{}, height_m{}, turn_radius_m{};
};

enum class Entry { Hover, Cruise };

struct FlightPlan {
    std::array<Waypoint, OT_MAX_FIXES> waypoints{};
    unsigned count{};
    double cruise_ground_speed_mps{};
    double final_orbit_radius_m{}; // zero requests braking, positive turns clockwise
    Entry entry{Entry::Hover};

    // Convert units and field names once for both review and activation.
    // ot_plan validates lengths, turn radii, bounds and height profiles.
    [[nodiscard]] bool geometry(OtRoute& route) const noexcept;
};

enum class StartStatus {
    Ready,
    AlreadyActive,
    InvalidAircraft,
    InvalidRoute,
    InvalidPublication,
    Unaligned
};
enum class LaneHealth {
    Available,
    Unqualified,
    WrongFrame,
    StaleNavigation,
    RepeatedNavigation,
    StaleAirData,
    ReversedAirData,
    StaleReadback,
    ReversedReadback,
    InvalidEstimate,
    ControlRejected,
    Isolated
};
enum class FrameStatus {
    Accepted,
    Inactive,
    OutOfSequence,
    OutsideReleaseWindow,
    InvalidInput,
    InsufficientSensors,
    RouteRejected,
    ControlRejected,
    NoConsensus,
    AuthorityExhausted
};

// Values from the lane whose entire command won the vote. Lift ratios
// include current bank. The acceleration budget excludes rotor lift.
struct WingDiagnostics {
    double lift_ratio{}, forecast_lift_ratio{}, forecast_axial_mps{};
    double available_lift_mps2{}, climb_limit_mps2{}, lateral_limit_mps2{};
    double min_true_airspeed_mps{}, airspeed_feedforward_mps2{};
    double path_error_m{}, lateral_mps2{}, yaw_rate_rad_s{};
    double energy_error_j_kg{}, energy_rate_request_w_kg{};
    double measured_rotor_fraction{}, combined_support_fraction{}, tilt_ceiling_rad{};
    bool level_support_possible{};

    // Scalar sanity and internal ordering only. The executive also
    // compares the selected report against the sample and last command.
    [[nodiscard]] bool within_limits() const noexcept;
};

struct FlightOutput {
    FrameNumber frame{};
    Actuators command{};
    unsigned selected_lane{}, voting_mask{}, isolated_mask{};
    unsigned crossing_rule{}, realigned_mask{}, resynchronized_mask{};
    unsigned leg{}, route_phase{}, mode{}, protection_flags{}, slew_mask{};
    bool returning{};
    double target_height_m{}, target_ground_speed_mps{}, target_climb_mps{};
    double target_course_rad{}, target_true_airspeed_mps{};
    unsigned selected_axes{}, rejoining_axes{}, selection_flags{};
    double roll_rad{}, pitch_rad{}, yaw_rad{};
    double energy_weight{}, bank_weight{}, heading_weight{};
    double residual_thrust_n{};
    BodyAxes residual_torque_nm{};
    WingDiagnostics wing{};
};

struct Decision {
    FrameStatus status{FrameStatus::Inactive};
    // A rejected frame reports input timing only. On acceptance, lane
    // statuses also include estimate, control and isolation checks.
    std::array<LaneHealth, lane_count> lanes{LaneHealth::Unqualified, LaneHealth::Unqualified,
                                             LaneHealth::Unqualified};
    [[nodiscard]] bool accepted() const noexcept { return status == FrameStatus::Accepted; }
};

class FlightController final
{
  public:
    // Logical time only. The caller supplies the clock, scheduler and
    // estimates. All durations are far below the half range of uint32_t.
    static constexpr Microseconds period_us = 5000;
    static constexpr Microseconds allowed_release_error_us = 1000;
    static constexpr Microseconds max_navigation_age_us = 5000;
    static constexpr Microseconds max_air_age_us = 25000;
    static constexpr Microseconds max_readback_age_us = 10000;

    FlightController() = default;
    FlightController(const FlightController&) = delete;

    [[nodiscard]] StartStatus start(const Aircraft& aircraft, const FlightPlan& route,
                                    const Actuators& previous, FrameNumber first_frame,
                                    Microseconds first_release_us) noexcept;

    // On rejection both committed state and output stay unchanged. A stale
    // output is never authorized for publication by a rejected decision.
    [[nodiscard]] Decision update(const SensorFrame& frame, FlightOutput& output) noexcept;
    [[nodiscard]] FrameStatus check_epoch(FrameNumber frame,
                                          Microseconds release_us) const noexcept;
    [[nodiscard]] FrameNumber expected_frame() const noexcept { return pilot_.next; }
    [[nodiscard]] bool active() const noexcept { return pilot_.active == 1; }
    void reset() noexcept;

  private:
    // Only the computer may stage a copy of all control histories. Public
    // callers cannot fork a running flight controller or bypass activation.
    friend class FlightComputer;
    FlightController& operator=(const FlightController&) = default;

    struct History {
        bool valid{};
        Microseconds navigation_us{}, air_us{}, readback_us{};
    };
    [[nodiscard]] LaneHealth qualify(const SensorFrame& frame, unsigned lane) const noexcept;

    Aircraft aircraft_{};
    F11Pilot pilot_{};
    Microseconds next_release_us_{};
    std::array<History, lane_count> history_{};
};

} // namespace opentriplex
