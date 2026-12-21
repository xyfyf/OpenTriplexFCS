// SPDX-License-Identifier: GPL-3.0-or-later
// 仅供内部使用 / Fixed storage for one tentative three-lane calculation.
#pragma once
#include "pilot11.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "vote11.h"
#include "Departure.hpp"
#include "MomentGuard.hpp"
#include "wing_internal.h"

namespace opentriplex::pilot
{
struct Candidate {
    OtSetpoint target{};
    F11Action action{};
    OtModeReport guidance{};
    const F11Sense *observation{}; // valid only during this tentative vote
    MomentContext moment_context{};
};

inline bool pair(unsigned mask)
{
    return mask == 3u || mask == 5u || mask == 6u || mask == 7u;
}

// A hold can save one observation for one tick. The other voter must
// now update. Never bridge a voter change, a return or a changed word.
inline unsigned carry(const F11Pilot& pilot, const F11PilotInput& input)
{
    const unsigned bit = pilot.pending_readback;
    const unsigned voters = pilot.last_votes;
    if (!bit || (bit & (bit - 1u)) || !(voters & bit) || voters == 7u ||
        (input.valid & ~pilot.quarantine) != voters || (input.reused_feedback & voters) != bit ||
        input.brake || pilot.brake || input.envelope.hold || input.rotor.stage != F11_ROUTE_REFERENCE)
        return 0u;
    const unsigned lane = bit == 1u ? 0u : bit == 2u ? 1u : 2u;
    return m11_commands_equal(&pilot.pending_measurement, &input.lane[lane].feedback) ? bit : 0u;
}

inline void require_readbacks(OtFlightRequest& request, unsigned fresh)
{
    const bool forward = request.intent == OT_OUTBOUND || request.intent == OT_CRUISE;
    request.await_readback_pair = forward && !pair(fresh);
    if (request.await_readback_pair || !forward)
        request.carried_feedback = 0u;
}

inline bool same_segment(const OtSetpoint *a, const OtSetpoint *b)
{
    return a->leg == b->leg && a->phase == b->phase && a->diverted == b->diverted;
}

// Each candidate uses its own sensor data, controller history and
// allocation. A gate may replay a lane from the same committed state.
bool prepare_route(const F11Pilot *pilot, const F11Sense *sample, F11PilotLane *next,
                   OtSetpoint *target, unsigned brake, const F11PilotInput& frame, unsigned lane,
                   wing::ApproachCrossing crossing = wing::ApproachCrossing::Local,
                   LaunchConstraint launch = LaunchConstraint::Local, bool peer_pause = false);
bool guide(const F11Pilot& pilot, const F11PilotInput& input, unsigned lane, F11PilotLane& next,
           Candidate& candidate);
bool propose(const F11Pilot *pilot, const F11Sense *sample, F11PilotLane *next,
             Candidate *candidate, M11Offer *offer, const F11ThrustLimits& limits,
             bool defer_moments = false);
[[nodiscard]] bool moment_clearance(const Candidate& proposal, const Candidate& supporter);
[[nodiscard]] bool supports_moments(const Candidate& proposal, const Candidate& supporter);
bool valid_rotor_reference(const F11RotorReference& rotor);

// The first four methods operate on private proposals. Only commit()
// may advance the caller's flight state and replace its command.
struct Cycle {
    const F11Pilot& baseline;
    const F11PilotInput& input;
    F11PilotLane next[3]{};
    Candidate candidates[3]{};
    M11Offer proposed[3]{};
    M11Ballot ballot{};
    F11IssuedFeedback feedback{};
    unsigned sensed{}, paths{}, computed{}, brake{}, resynchronized{};
    unsigned gate{}, realigned{}, quarantine{}, limited{};
    // 唯一几何相容对 / Only a sole compatible navigation pair can exclude a third lane.
    // Control failures and quarantine may further narrow this mask, never widen it.
    unsigned geometry_mask{7u};

    [[nodiscard]] unsigned prepare();
    [[nodiscard]] unsigned compute();
    [[nodiscard]] unsigned vote();
    [[nodiscard]] bool track_issued();
    void commit(F11Pilot& state, F11PilotOutput& output) const;
};
} // namespace opentriplex::pilot
#endif
