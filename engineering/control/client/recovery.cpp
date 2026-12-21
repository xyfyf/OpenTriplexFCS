// SPDX-License-Identifier: GPL-3.0-or-later
// One fixed observation per case. No route publication or actuator transport.
#include <RecoveryController.hpp>
#include <cmath>
#include <cstdio>

namespace
{
using namespace opentriplex;

bool check(unsigned station, bool jam, RecoveryStatus expected)
{
    F11Sense m{.density = 1.225, .mass = 2400., .winding = .5};
    m.nav.q[0] = std::cos(.065);
    m.nav.q[2] = std::sin(.065);
    m.nav.p[2] = -12.;
    m.nav.v[0] = 60.;
    m.speed = 60. * std::cos(.13);
    m.wing_fraction = .98;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        m.feedback.thrust[j] = 740.;
        m.feedback.tilt[j] = F11_HALF_PI;
    }
    m.feedback.surface[2] = m.feedback.surface[3] = .11;
    RecoveryController event;
    if (!event.start(m.feedback, 1u))
        return false;

    // The fault identity is an input from an independent monitor.
    if (jam) {
        m.jammed = 1u << station;
        m.feedback.tilt[station] -= .02;
    } else {
        m.unavailable = 1u << station;
        m.feedback.thrust[station] = 0.;
    }
    F11PilotInput frame{.frame = 1u, .valid = 7u};
    for (unsigned i = 0; i < 3; ++i) {
        frame.sample_frame[i] = frame.frame;
        frame.lane[i] = m;
    }
    RecoveryProposal result{};
    const auto status = event.update(frame, result);
    std::printf("%s station %u: ", jam ? "tilt jam" : "motor off", station);
    if (status == RecoveryStatus::Accepted)
        std::printf("research proposal, votes=%u support=%.4f thrust=%.1f N tilt=%.5f rad\n",
                    result.voters, result.minimum_support, result.action.command.thrust[station],
                    result.action.command.tilt[station]);
    else
        std::puts("no proposal");
    return status == expected;
}
} // namespace

int main()
{
    return check(1u, false, RecoveryStatus::Accepted) &&
           check(0u, false, RecoveryStatus::InsufficientAuthority) &&
           check(0u, true, RecoveryStatus::Accepted) ? 0 : 1;
}
