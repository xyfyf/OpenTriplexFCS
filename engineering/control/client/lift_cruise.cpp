// SPDX-License-Identifier: GPL-3.0-or-later
// Four lift rotors cannot borrow vertical thrust from two pushers.
#include <DynamicRecovery.hpp>
#include <cstdio>

using namespace opentriplex;

int main()
{
    constexpr double mass = 2400., weight = mass * F11_G;
    RecoveryFrame x{};
    for (auto& s : x.lane) {
        s.fresh = true;
        auto& m = s.sense;
        m.density = 1.225;
        m.mass = mass;
        m.nav.q[0] = 1.;
        for (unsigned j = 0; j < 4u; ++j)
            m.feedback.thrust[j] = weight / 4.;
        m.feedback.tilt[4] = m.feedback.tilt[5] = F11_HALF_PI;
        s.demand.up_n = weight;
    }
    DynamicRecovery run;
    if (!run.start(Configuration::LiftFourCruiseTwo, x.lane[0].sense.feedback, 0))
        return 1;

    RecoveryPreview p{};
    for (unsigned k = 0; k < 80u; ++k) {
        x.frame = k;
        for (auto& s : x.lane) {
            s.frame = k;
            if (k == 4u) {
                s.sense.unavailable = 1u;
                s.sense.feedback.thrust[0] = 0.;
            }
        }
        const auto status = run.step(x, p);
        const bool settled = k == 2u || k == 3u;
        const auto expected = k >= 4u ? PreviewStatus::SupportShortfall :
                              settled ? PreviewStatus::Settled : PreviewStatus::Transient;
        if (status != expected)
            return 1;
        const auto& r = p.reviews[p.selected];
        if (k >= 4u && (!(r.short_axes & 2u) || r.support_fraction >= .95 ||
                        r.steady_support_ceiling >= .90 || r.steady_support_ceiling <= .89 ||
                        r.predicted_error.up_n < weight - 21000. - 1.e-6))
            return 1;
        if (k == 3u || k == 4u || k == 79u)
            std::printf("k=%u settled=%d support_floor=%.3f ceiling=%.3f up_error=%.1f N pitch_error=%.1f Nm\n",
                        k, settled, r.support_fraction, r.steady_support_ceiling, r.predicted_error.up_n,
                        r.predicted_error.pitch_nm);
        for (auto& s : x.lane)
            s.sense.feedback = p.predicted;
    }
    return 0;
}
