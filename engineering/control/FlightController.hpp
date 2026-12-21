// SPDX-License-Identifier: GPL-3.0-or-later
// Start here. One object owns three input histories, route cursors and
// control states. Each lane's navigation estimate comes from the caller.
#pragma once
#include "AirDataMonitor.hpp"
#include "FlightEnvelope.hpp"
#include "RotorDirector.hpp"
#include "VerticalPath.hpp"

namespace opentriplex
{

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
    RotorProcedure rotor{};
    OtApproachLimits approach{};    // optional final straight, zero disables
    double wind_speed_margin_mps{}; // automatic excursion on level legs, fly-by turns and orbits
    OtLaunchLimits launch{};        // measured acceleration and wing takeover from hover
    OtCorridorLimits corridor{};    // optional boundary relative to the compiled line or arc
    double min_projected_support{}; // zero or .90..1 times weight, nominal vector model
    OtMomentFloor moment_floor{};   // N m on both sides of each axis, zeroed disables
    OtAttitudeLimits attitude_limits{}; // roll and pitch accelerations in rad/s^2
    OtRateSchedule rate_schedule{};     // optional measured rotor, transfer and wing gains
    bool schedule_allocation{};         // unload differential thrust onto effective surfaces
    std::optional<EnvelopeProfile> envelope{};
    OtCruiseSplit cruise_split{};       // optional steady wing trim, each side sums to one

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
    InvalidProcedure,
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
    ChangedReadback,
    InvalidAirData,
    AirDataDisagreement,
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
    AirDataDisagreement,
    RouteRejected,
    ControlRejected,
    NoConsensus,
    AuthorityExhausted,
    EnvelopeRejected
};

// Values from the lane whose entire command won the vote. Lift ratios
// include current bank. The acceleration budget excludes rotor lift.
struct WingDiagnostics {
    double lift_ratio{}, forecast_lift_ratio{}, forecast_axial_mps{};
    double available_lift_mps2{}, climb_limit_mps2{}, lateral_limit_mps2{};
    double min_true_airspeed_mps{}, airspeed_feedforward_mps2{};
    double path_error_m{}, path_course_rad{}, lateral_mps2{}, yaw_rate_rad_s{};
    double path_curvature_per_m{}, turn_curvature_per_m{}, turn_gradient_per_m2{};
    double preview_half_width_m{}, roll_feedforward_rad_s{};
    double energy_error_j_kg{}, energy_rate_request_w_kg{};
    double measured_rotor_fraction{}, combined_support_fraction{}, tilt_ceiling_rad{};
    bool level_support_possible{};
    OtFlowProtection flow{};
    OtEnergyProtection energy_guard{};
    OtCorridorReport corridor{};
    OtReloadReport reload{};
    OtSlipReport slip{};
    OtClimbPower climb_power{};
    double climb_feed_mps2{};
    unsigned measured_protection{};
    OtWindResponse wind_response{};
    double thrust_accel_mps2{}, vertical_accel_mps2{}, pitch_upper_rad{};

    // Scalar sanity and internal ordering only. The executive also
    // compares the selected report against the sample and last command.
    [[nodiscard]] bool within_limits() const noexcept;
};

struct FlightOutput {
    FrameNumber frame{};
    Actuators command{};
    unsigned selected_lane{}, voting_mask{}, isolated_mask{};
    unsigned fresh_readback_mask{}; // voting lanes with a new actuator sample
    unsigned carried_readback_mask{}; // one unspent observation, previous frame only
    unsigned crossing_rule{}, realigned_mask{}, resynchronized_mask{};
    unsigned leg{}, route_phase{}, mode{}, protection_flags{}, slew_mask{};
    bool returning{};
    bool diverted{}; // the early stop does not qualify for a planned arrival
    double target_height_m{}, target_ground_speed_mps{}, target_climb_mps{};
    double target_course_rad{}, target_true_airspeed_mps{};
    unsigned selected_axes{}, rejoining_axes{}, selection_flags{};
    double roll_rad{}, pitch_rad{}, yaw_rad{};
    double energy_weight{}, bank_weight{}, heading_weight{};
    double surface_priority{}; // normalized allocator preference, not delivered torque
    double residual_thrust_n{};
    BodyAxes residual_torque_nm{};
    WingDiagnostics wing{};
    RotorReport rotor{};
    OtApproachReport approach{};
    OtTangentReport tangent{};
    OtWindReport wind{};
    OtTurnReport turn{};
    OtVectorReport thrust_vector{};
    OtBalanceReport balance{};
    F11IssuedFeedback feedback{}; // demand, issued residual and reserves by tracking lane
    bool moment_hold{};           // selected proposal re-evaluated without further transfer
    // Distinguish which limits were imposed and which the solver reached.
    unsigned capped_stations{}, binding_stations{};
    double thrust_bound_n{};
    OtLaunchReport launch{};
    double target_acceleration_mps2{}, target_climb_accel_mps2{};
    VerticalPathReport vertical_path{};  // only while a non-level route owns height
    OtAttitudeReport attitude_profile{}; // common origin and the winning roll/pitch trajectory
    F11RateReport rates{};               // roll, pitch and yaw contributions before allocation
    EnvelopeReport envelope{};
};

struct Decision {
    FrameStatus status{FrameStatus::Inactive};
    // A rejected frame still reports input and air-data checks. On
    // acceptance the statuses also include control and isolation.
    std::array<LaneHealth, lane_count> lanes{LaneHealth::Unqualified, LaneHealth::Unqualified,
                                             LaneHealth::Unqualified};
    AirReport air{};
    RotorReport rotor{};
    EnvelopeReport envelope{};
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
    [[nodiscard]] bool confirms_envelope(const SensorFrame& frame,
                                         const FlightOutput& output) const noexcept;
    // Review a proposed turn against this controller's *pre-update*
    // history. The caller still has to check the navigation, vote and
    // actuator publication. This does not advance any state.
    [[nodiscard]] bool confirms_turn(const SensorFrame& frame,
                                     const FlightOutput& output) const noexcept;
    // Check selection authority and one-tick reference motion against
    // the previous winner, independently of the reference generator.
    [[nodiscard]] bool confirms_selection(const SensorFrame& frame,
                                          const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_vector(const SensorFrame& frame,
                                       const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_moments(const SensorFrame& frame,
                                        const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_slip(const SensorFrame& frame,
                                     const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_wind(const SensorFrame& frame,
                                     const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_attitude(const SensorFrame& frame,
                                         const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_rate(const SensorFrame& frame,
                                     const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_climb(const SensorFrame& frame,
                                      const FlightOutput& output) const noexcept;
    // Review the most recent successful update on the *post-update*
    // controller, using that update's original measurements.
    [[nodiscard]] bool confirms_feedback(const SensorFrame& frame,
                                         const FlightOutput& output) const noexcept;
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
        Actuators readback{};
        std::optional<double> hottest_winding_c{};
    };
    [[nodiscard]] LaneHealth qualify(const SensorFrame& frame, unsigned lane) const noexcept;
    [[nodiscard]] EnvelopeReport envelope_for(const SensorFrame& frame, unsigned lanes) const noexcept;
    [[nodiscard]] bool reused_readback(const SensorFrame& frame, unsigned lane) const noexcept;
    [[nodiscard]] bool reviewable(const SensorFrame& frame,
                                  const FlightOutput& output) const noexcept;
    [[nodiscard]] bool confirms_reload(const SensorFrame& frame, const FlightOutput& output,
                                       bool repeated) const noexcept;

    Aircraft aircraft_{};
    std::optional<EnvelopeProfile> envelope_{};
    EnvelopeReport last_envelope_{};
    AirDataMonitor air_monitor_{};
    RotorDirector rotor_{};
    F11Pilot pilot_{};
    F11Actuators feedback_origin_{}; // slew origin of the last successful update
    Microseconds next_release_us_{};
    std::array<History, lane_count> history_{};
};

} // namespace opentriplex
