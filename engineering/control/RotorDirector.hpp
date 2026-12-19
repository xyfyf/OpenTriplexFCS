// SPDX-License-Identifier: GPL-3.0-or-later
// Airborne vertical procedures for a nominal six-tilt plan.
// No ground takeoff, surface contact detection or automatic disarm.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
struct HoverDeparture {
    double initial_height_m{}; // local height of the initial airborne hover
};

struct HoverArrival {
    double surface_height_m{};  // local landing-area datum
    double final_clearance_m{}; // desired height above that surface, >= 3 m
    double escape_height_m{};   // local go-around height
};

struct RotorProcedure {
    std::optional<HoverDeparture> departure{};
    std::optional<HoverArrival> arrival{};
};

enum class RotorPhase {
    Disabled,
    DepartureHold,
    Climbing,
    Ready,
    OnRoute,
    DepartureAborted,
    DivertedHold,
    ArrivalHold,
    Descending,
    FinalHover,
    GoAround,
    EscapeHover
};

[[nodiscard]] const char *rotor_phase_name(RotorPhase phase) noexcept;

enum class RotorReason : unsigned {
    InvalidCommand = 1u,
    ExpiredCommand = 2u,
    WaitingForStability = 4u,
    RenewDeparture = 8u,
    Tracking = 16u,
    GroundReference = 32u,
    WrongPhase = 64u,
    EarlyReturn = 128u,
    EscapeRequested = 256u,
    MeasuredSupport = 512u,
    Readback = 1024u,
    AwaitingPeer = 2048u
};

struct RotorReport {
    RotorPhase phase{RotorPhase::Disabled};
    unsigned reasons{}, tracking_lanes{}, stable_lanes{}, range_lanes{}, evidence_lanes{};
    // Nonzero only when clearance is being used to authorize this frame.
    unsigned clearance_lanes{};
    // A one-frame stagger may contribute one *held* readback. Its
    // matching new observation must be on another accepted channel.
    unsigned fresh_stable_lanes{}, carried_lanes{};
    std::array<unsigned, lane_count> stable_samples{};
    double reference_height_m{}, reference_climb_mps{}, reference_acceleration_mps2{};
    [[nodiscard]] bool has(RotorReason reason) const noexcept
    {
        return (reasons & static_cast<unsigned>(reason)) != 0u;
    }
};

class RotorDirector final
{
  public:
    static constexpr unsigned stabilization_samples = 20;
    static constexpr FrameNumber command_lifetime_frames = 40;
    static constexpr Microseconds max_range_age_us = 100000;

    // The controller calls prepare() on a copy. observe() sees only the
    // accepted ballot. Both are public for standalone guidance evaluation.
    [[nodiscard]] bool start(const RotorProcedure& procedure, const OtPlan& plan,
                             const Aircraft& aircraft) noexcept;
    [[nodiscard]] bool prepare(const SensorFrame& frame, unsigned eligible,
                               F11RotorReference& reference, RotorReport& report) noexcept;
    void observe(const F11PilotOutput& accepted) noexcept;
    [[nodiscard]] RotorPhase phase() const noexcept { return phase_; }

  private:
    struct Anchor {
        double north{}, east{}, height{};
    };
    struct Evidence {
        Microseconds readback_us{};
        Actuators measured{};
        double wing_fraction{};
        unsigned count{};
        bool seen{};
        std::optional<GroundClearance> range{};
        [[nodiscard]] bool accept(const LaneSample& lane, Microseconds now, bool& fresh) noexcept;
    };

    struct ReleaseWindow {
        RotorAction action{RotorAction::Hold};
        FrameNumber frame{}, issued{};
        unsigned fresh{}, eligible{};
        bool committed{};
    };

    // Return only the stable lanes with new physical readbacks this frame.
    [[nodiscard]] unsigned qualify(const SensorFrame& frame, unsigned eligible, bool arrival,
                                   RotorReport& report) noexcept;
    [[nodiscard]] unsigned release_pair(const SensorFrame& frame, RotorAction action,
                                        RotorReport& report) noexcept;
    void departure(const SensorFrame& frame, RotorAction action, RotorReport& report) noexcept;
    void arrival(const SensorFrame& frame, RotorAction action, RotorReport& report) noexcept;
    void move_to(double height, double speed) noexcept;
    void arrest() noexcept;

    RotorProcedure procedure_{};
    Anchor origin_{}, destination_{};
    RotorPhase phase_{RotorPhase::Disabled};
    double mass_kg_{}, height_{}, climb_{};
    std::array<Evidence, lane_count> evidence_{};
    ReleaseWindow pending_{};
    FrameNumber ready_frame_{}, last_frame_{};
    unsigned final_leg_{};
    bool numbered_{}, diverted_{}, approach_started_{}, release_held_{};
};
} // namespace opentriplex
