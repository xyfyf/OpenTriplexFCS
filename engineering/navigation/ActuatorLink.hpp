// SPDX-License-Identifier: GPL-3.0-or-later
// 双路指令和独立读回 / In-memory transport boundary, no device I/O.
// Call in chronological order on one owner. A path identifier and CRC
// detect some mistakes. They do not prove identity or independence.
#pragma once
#include "FlightExecutive.hpp"
#include <array>
#include <cstdint>
#include <span>

namespace opentriplex
{
enum class LinkPath : std::uint8_t { A, B };

enum class LinkStatus {
    Inactive,
    Busy,
    InvalidStart,
    Encoded,
    AwaitingPublication,
    Open,
    WrongSize,
    BadCrc,
    BadFormat,
    WrongPath,
    WrongSource,
    WrongEpoch,
    WrongFrame,
    WrongCommand,
    WrongTime,
    InvalidVector,
    InvalidVote,
    MotionRejected,
    Duplicate,
    Conflict,
    ClockReversed,
    Deadline,
    EpochExhausted,
    Inhibited,
    Waiting,
    Paired,
    Delivered,
    MissingFeedback,
    Attached
};

// Big endian, 32-byte header, 16 binary64 values, CRC-32C. A pair
// carries one complete vector twice. No structure padding is transmitted.
using ActuatorPacket = std::array<std::uint8_t, 164>;
using PacketBytes = std::span<const std::uint8_t>;

struct CommandStamp {
    ReleaseTicket ticket{};
    std::uint32_t content_crc{}; // command with path normalized to A
    bool operator==(const CommandStamp&) const = default;
};

struct DeliveredCommand {
    CommandStamp stamp{};
    Microseconds published_us{}, received_us{};
    unsigned selected_lane{}, voting_mask{}, isolated_mask{}, mode{};
    Actuators requested{};
};

// An external measurement source supplies every field. An application
// timestamp identifies the common latch event seen by the three observers.
// Fault bits concern this observation, in ActuatorMonitor axis order.
struct ActuatorReadback {
    CommandStamp applied{};
    Microseconds applied_us{}, sampled_us{};
    unsigned lane{}, faulty_axes{};
    Actuators measured{};
};

[[nodiscard]] LinkStatus encode_command(const Publication& publication, LinkPath path,
                                        ActuatorPacket& packet) noexcept;
[[nodiscard]] LinkStatus encode_readback(const ActuatorReadback& observation, LinkPath path,
                                         ActuatorPacket& packet) noexcept;

// On the receiving side both paths must match before take() can return
// the request. A conflict, missed deadline or reversed clock latches.
// Calling take() also polls the deadline when no packets have arrived.
class CommandReceiver final
{
  public:
    static constexpr Microseconds max_delivery_us = 500;
    static constexpr Microseconds cutoff_us =
        FlightExecutive::period_us - FlightController::allowed_release_error_us;

    CommandReceiver() = default;
    CommandReceiver(const CommandReceiver&) = delete;
    CommandReceiver& operator=(const CommandReceiver&) = delete;

    [[nodiscard]] LinkStatus start(const ExecutiveConfig& schedule,
                                   const Actuators& previous) noexcept;
    [[nodiscard]] LinkStatus receive(LinkPath path, PacketBytes bytes,
                                     Microseconds arrived_us) noexcept;
    [[nodiscard]] LinkStatus take(Microseconds now_us, DeliveredCommand& result) noexcept;
    [[nodiscard]] ReleaseTicket expected() const noexcept { return expected_; }
    [[nodiscard]] unsigned paths() const noexcept { return paths_; }
    [[nodiscard]] LinkStatus status() const noexcept { return status_; }
    void stop() noexcept;

  private:
    [[nodiscard]] LinkStatus tick(Microseconds now) noexcept;
    LinkStatus inhibit(LinkStatus reason) noexcept;

    ReleaseTicket expected_{};
    FrameNumber first_frame_{};
    Microseconds nominal_us_{}, last_us_{};
    Actuators previous_{};
    DeliveredCommand candidate_{};
    ActuatorPacket first_{};
    unsigned paths_{};
    LinkStatus status_{LinkStatus::Inactive};
};

// Airframe observations have a separate owner and must correspond to
// the indicated feedback sampling instant. The link cannot invent them.
struct AerodynamicSample {
    bool qualified{};
    Microseconds sampled_us{};
    double wing_support_fraction{}, wind_down_mps{};
    std::optional<NorthEastDown> external_wind_mps{};
    std::optional<Microseconds> external_wind_time_us{};
};
using AerodynamicSamples = std::array<AerodynamicSample, lane_count>;

struct ReadbackReport {
    LinkStatus status{LinkStatus::Inactive};
    unsigned path_a{}, path_b{}, conflicts{}, faulty_lanes{}, incoherent_time{};
    unsigned missing_air{}, attached_lanes{};
    std::array<unsigned, lane_count> faulty_axes{};
    [[nodiscard]] bool attached() const noexcept { return status == LinkStatus::Attached; }
};

// 飞控侧仅收集观测，跨通道数值一致性由 ActuatorMonitor 负责。
// Call expect() with a successful publication. Attach exactly once to
// its successor frame, before FlightExecutive::prepare. The bootstrap
// frame must use independently supplied initial feedback.
class ReadbackCollector final
{
  public:
    ReadbackCollector() = default;
    ReadbackCollector(const ReadbackCollector&) = delete;
    ReadbackCollector& operator=(const ReadbackCollector&) = delete;

    [[nodiscard]] LinkStatus start(const ExecutiveConfig& schedule) noexcept;
    [[nodiscard]] LinkStatus expect(const Publication& publication) noexcept;
    [[nodiscard]] LinkStatus receive(unsigned lane, LinkPath path, PacketBytes bytes,
                                     Microseconds arrived_us) noexcept;
    [[nodiscard]] ReadbackReport attach(MeasurementFrame& next,
                                        const AerodynamicSamples& environment) noexcept;
    [[nodiscard]] LinkStatus status() const noexcept { return status_; }
    void stop() noexcept;

  private:
    struct Reading {
        ActuatorReadback observation{};
        ActuatorPacket first{};
        unsigned paths{};
    };

    [[nodiscard]] LinkStatus tick(Microseconds now) noexcept;
    [[nodiscard]] ReadbackReport assemble(const AerodynamicSamples& environment) const noexcept;

    CommandStamp expected_{};
    FrameNumber first_frame_{};
    Microseconds nominal_us_{}, published_us_{}, last_us_{};
    std::array<Reading, lane_count> lanes_{};
    unsigned conflicts_{};
    LinkStatus status_{LinkStatus::Inactive};
};
} // namespace opentriplex
