// SPDX-License-Identifier: GPL-3.0-or-later
// 从发布到下一帧采集 / Two input frames, no vehicle or physical bus.
#include "ExampleExecutive.hpp"
#include <ActuatorLink.hpp>
#include <cstdio>

using namespace opentriplex;

int main()
{
    // 1. Flight software and endpoint share a schedule and starting command.
    static FlightExecutive executive;
    CommandReceiver endpoint;
    ReadbackCollector collector;
    const auto config = example::configuration();
    const auto previous = example::hover();
    if (!executive.align(example::initial_alignment()) ||
        executive.start(config, example::aircraft, example::local_route(), previous) !=
            Activation::Ready ||
        endpoint.start(config, previous) != LinkStatus::Open ||
        collector.start(config) != LinkStatus::AwaitingPublication)
        return 1;

    // 2. Only a successful publication goes into the two transport copies.
    const auto ready = executive.prepare(example::observation());
    if (!ready.ready())
        return 2;
    const auto opened = config.first_release_us + FlightExecutive::opens_us;
    Publication publication{};
    if (!executive.publish(example::permit(ready.ticket, opened), opened + 100, publication)
             .published() ||
        collector.expect(publication) != LinkStatus::Open)
        return 3;

    // 3. The endpoint owns its local receive time and checks both paths.
    const auto t = publication.time_us;
    ActuatorPacket a{}, b{};
    DeliveredCommand delivery{};
    if (encode_command(publication, LinkPath::A, a) != LinkStatus::Encoded ||
        encode_command(publication, LinkPath::B, b) != LinkStatus::Encoded ||
        endpoint.receive(LinkPath::A, a, t + 80) != LinkStatus::Waiting ||
        endpoint.receive(LinkPath::B, b, t + 100) != LinkStatus::Paired ||
        endpoint.take(t + 110, delivery) != LinkStatus::Delivered)
        return 4;

    // 4. Fixed independent observations stand in for an external latch,
    // load sensors and feedback instruments. No command-to-measurement copy.
    AerodynamicSamples air{};
    for (unsigned lane = 0; lane < lane_count; ++lane) {
        ActuatorReadback observation{
            .applied = delivery.stamp, .applied_us = t + 150, .sampled_us = t + 1200, .lane = lane};
        observation.measured.thrust_newtons.fill(3922. + lane);
        air[lane] = {.qualified = true,
                     .sampled_us = observation.sampled_us,
                     .wing_support_fraction = 0.,
                     .external_wind_mps = NorthEastDown{}};
        if (encode_readback(observation, LinkPath::A, a) != LinkStatus::Encoded ||
            encode_readback(observation, LinkPath::B, b) != LinkStatus::Encoded ||
            collector.receive(lane, LinkPath::B, b, t + 1300 + 10 * lane) != LinkStatus::Waiting ||
            collector.receive(lane, LinkPath::A, a, t + 1305 + 10 * lane) != LinkStatus::Paired)
            return 5;
    }

    // 5. Next IMU epoch. The slower instruments keep their original times.
    MeasurementFrame next{.number = 1, .release_us = 2 * example::tick_us};
    for (auto& lane : next.lanes)
        lane.sensors.imu =
            ImuData{.a = {0.f, 0.f, -9.80665f}, .temp_c = 25.f, .us = next.release_us};
    const auto receipt = collector.attach(next, air);
    if (!receipt.attached())
        return 6;
    const auto second = executive.prepare(next);
    if (!second.ready())
        return 7;
    std::printf(
        "published_us=%u delivered_us=%u readback_lanes=%u tracking_lanes=%u next_frame=%u\n",
        static_cast<unsigned>(delivery.published_us), static_cast<unsigned>(delivery.received_us),
        receipt.attached_lanes, second.tracking.usable_lanes,
        static_cast<unsigned>(second.ticket.frame));
    executive.stop();
    return 0;
}
