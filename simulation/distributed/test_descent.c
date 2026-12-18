/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "nodes.h"
#include "tilt_internal.h"
#include <assert.h>
#include <stdio.h>

static F11Sense trim(void)
{
    F11Sense m = {.mass = 2400., .density = 1.225, .winding = .5};
    m.nav.q[0] = 1.;
    for (unsigned j = 0; j < 6; ++j) m.feedback.thrust[j] = 4000.;
    return m;
}

/* Synthesize a sampled momentum balance, independent of the event router.
 * Two warm-up publications, then three declining outer readbacks. */
static D13Descent sequence(unsigned station, unsigned policy, unsigned fault)
{
    D13Descent state = {0};
    F11Sense m = trim();
    F11Action offer = {.command = m.feedback};
    double sign = station == 3 ? -1. : 1.;
    for (unsigned k = 0; k < 5; ++k) {
        double dx = k < 2 ? 0. : (double)(k-1);
        m.feedback.thrust[station] = 4000. - 360.*dx;
        m.nav.omega[0] = -sign * 4.*360.*dx*dx*.0025/4800.;
        double accel = F11_G - (24000. - 360.*dx)/2400.;
        if (fault == 1) accel += .071;
        if (fault == 2) m.nav.omega[0] = 0.;
        if (fault == 3) m.speed = 3.;
        if (fault == 4) m.feedback.tilt[1] = .0351;
        if (fault == 5) offer.command.thrust[station] = 1400.;
        if (fault == 6) {
            m.feedback.thrust[3-station] = m.feedback.thrust[station];
            accel += 360.*dx/2400.;
        }
        if (fault == 7 && k == 3) {
            d13_interrupted(&state);
            continue;
        }
        d13_observe_loss(&state, policy, &m, fault != 8, accel);
        if (k < 4 || fault || policy == D13_NORMAL) assert(!state.evidence.active);
        else {
            assert(state.evidence.active == (1u << station));
            assert(state.evidence.count == 3);
            assert(fabs(state.evidence.predicted-state.evidence.observed) < 1.e-12);
        }
        d13_published(&state, &offer);
    }
    return state;
}

static void exercise(unsigned station, unsigned policy)
{
    D13Descent state = sequence(station, policy, 0);
    F11Sense m = trim();
    F11Action out = {0};
    F11Law law = {0};
    F11Target target = {0};
    double reference = state.evidence.reference;
    d13_interrupted(&state);
    d13_observe_loss(&state, policy, &m, false, 0.);
    assert(state.evidence.reference == reference && state.evidence.count == 0);
    assert(d13_control(&state, policy, &law, &m, &target, 0., &out));
    assert(f11_recheck(&m, &out) && law.steps == 1);
    if (policy == D13_NORMAL) {
        assert(!m.unavailable && out.command.thrust[station] > 3000.);
        return;
    }
    assert(m.unavailable == (1u << station) && out.command.thrust[station] == 0.);
    if (policy == D13_ISOLATE) {
        assert(reference == 0. && fabs(out.demand[0] - 2400.*F11_G) < 1.e-8);
        return;
    }
    assert(reference >= 1.1 && reference <= 3.8);
    assert((station == 3 ? 1. : -1.) * out.demand[3] > 0.);
    assert(fabs(out.demand[0] - 2400.*(F11_G - 2.)) < 1.e-8);
    if (policy >= D13_LOCAL) {
        for (unsigned j = 0; j < 6; ++j)
            if (j != station) assert(fabs(out.command.thrust[j] - 4000.) <= 800.);
        assert(out.limited & 2u);
        assert(fabs(out.residual[1]) > 1000.);
    }
    /* Altering the physical residual after the solve must fail recheck. */
    out.residual[0] += 1.;
    assert(!f11_recheck(&m, &out));
}

static void coast_limits(void)
{
    D13Coast c = {.enabled = true, .control = true};
    V11Pair pair = v11_instruments(0, -5., 1.);
    d13_coast(&c, true, true, &pair, 2.);
    assert(c.valid && !c.age && c.down == -5. && c.velocity == 1.);
    for (unsigned k = 1; k <= D13_COAST_FRAMES; ++k) {
        d13_coast(&c, true, false, NULL, 2.);
        double t = (double)k/200.;
        assert(c.valid && c.age == k && !c.used);
        assert(fabs(c.down - (-5. + t + t*t)) < 1.e-12);
        assert(fabs(c.velocity - 1. - 2.*t) < 1.e-12);
    }
    d13_coast(&c, true, false, NULL, 2.);
    assert(!c.valid && !c.age && c.enabled && c.control && !c.used && !c.adjusted);
    d13_coast(&c, true, true, &pair, 2.);
    d13_coast(&c, false, false, NULL, 0.);
    assert(!c.valid && c.enabled && c.control);
    d13_coast(&c, true, false, NULL, 0.);
    assert(!c.valid);

    D13Descent s = {.coast = {.enabled = true, .valid = true, .control = true,
                              .age = 4, .down = -5.}};
    F11Sense m = trim();
    m.nav.p[2] = 1.;
    F11Law law = {0};
    F11Action action = {0};
    F11Target target = {.altitude = 5.};
    assert(d13_control(&s, D13_ENDPOINT, &law, &m, &target, 0., &action));
    assert(s.coast.adjusted && m.nav.p[2] == 1. && fabs(s.coast.local_down + 4.97) < 1.e-10);
    assert(fabs(action.demand[0] - 2400.*(F11_G + .042)) < 1.e-7);
    assert(f11_recheck(&m, &action));
}

static void rolling_window(unsigned station, bool gap, bool both)
{
    D13Descent s = {.confirm = D13_EXTRA, .integral = {.enabled = true}};
    F11Sense m = trim();
    F11Action a = {.command = m.feedback};
    double sign = station ? 1. : -1.;
    /* Multiple wraps at constant trim followed by a slow 2.0% decay. */
    for (unsigned k = 0; k <= 26; ++k) {
        double age = k < 20 ? 0. : (double)(k-20);
        m.feedback.thrust[station] = 4000. - 80.*age;
        if (both) m.feedback.thrust[3-station] = m.feedback.thrust[station];
        m.nav.omega[0] = sign*4.*80.*age*age*.0025/4800.;
        double accel = F11_G - (24000. - (both ? 160. : 80.)*age)/2400.;
        if (gap && k == 22) {
            d13_interrupted(&s);
            continue;
        }
        d13_observe_loss(&s, D13_ENDPOINT, &m, true, accel);
        if (k == 26 && !gap && !both) {
            assert(s.evidence.active == (1u << station) && s.evidence.count == 6u);
            assert(fabs(s.evidence.predicted - s.evidence.observed) < 1.e-12);
        } else assert(s.evidence.active == 0 && s.evidence.count == 0);
        d13_published(&s, &a);
    }
}

/* The candidate drops by 80 N per frame. Integrate the moment from the
 * two measured outer rotors independently, including any opposite step.
 * Center the selected acceleration increment at zero to exercise .015
 * exactly, without a second rounding from subtracting nonzero samples. */
static D13Descent tail(unsigned station, bool sustained, unsigned interval, double delta,
                       double first_sent, double anchor, double final, unsigned skip)
{
    D13Descent s = {.confirm = D13_EXTRA,
                    .integral = {.enabled = true, .sustained = sustained}};
    F11Sense m = trim();
    F11Action a = {.command = m.feedback};
    const unsigned other = 3u - station;
    const double sign = station == 0 ? 1. : -1.;
    double previous = 0.;
    for (unsigned k = 0; k < 8; ++k) {
        double age = k ? (double)(k-1) : 0.;
        m.feedback.thrust[station] = 4000. - 80.*age;
        m.feedback.thrust[other] = k == 1 ? anchor : (k == 7 ? final : 4000.);
        a.command.thrust[other] = k ? 3949.75 : first_sent;
        double contrast = m.feedback.thrust[station] - m.feedback.thrust[other];
        m.nav.omega[0] += sign*4.*.0025*(previous + contrast)/4800.;
        previous = contrast;
        double accel = age < interval ? .03125*(age + 1. - interval)
                                      : delta + .03125*(age - interval);
        /* A lane can compute a candidate but fail its publication gate. */
        D13Descent trial = s;
        d13_observe_loss(&trial, D13_ENDPOINT, &m, true, accel);
        if (k < 7) assert(!trial.evidence.active);
        if (k == skip) {
            if (skip == 7) assert(trial.evidence.active == (1u << station));
            d13_interrupted(&s);
            assert(!s.integral.count && !s.integral.cursor && !s.evidence.active);
            continue;
        }
        d13_published(&trial, &a);
        s = trial;
    }
    return s;
}

static void sustained_limits(unsigned station)
{
    unsigned mask = 1u << station;
    double edge = .015;
    for (unsigned interval = 5; interval <= 6; ++interval) {
        double increments[] = {nextafter(edge, 0.), edge, nextafter(edge, 1.)};
        for (unsigned i = 0; i < 3; ++i) {
            D13Descent base = tail(station, false, interval, increments[i], 4000., 4000., 4000., 8);
            D13Descent test = tail(station, true, interval, increments[i], 4000., 4000., 4000., 8);
            assert(base.evidence.active == mask);
            assert(test.evidence.active == (i == 2 ? mask : 0));
            assert(test.evidence.candidate == test.evidence.active);
            assert(test.evidence.count == (i == 2 ? D13_EXTRA : 0));
        }
    }

    /* Opposite reading 4000 minus 50.25 equals the repeated request.
     * An upper measurement bound of 3899.5 + 50.25 is exactly on it. */
    assert(tail(station, true, 6, .03, 4000., 4000., 3899.5, 8).evidence.active == mask);
    assert(!tail(station, true, 6, .03, 4000., 4000., 3899., 8).evidence.active);
    assert(tail(station, false, 6, .03, 4000., 4000., 3899., 8).evidence.active == mask);
    /* Change just the earlier readback or just the oldest publication.
     * The latter contributes solely to the first two-request minimum. */
    assert(!tail(station, true, 6, .03, 4000., 4000.5, 3899.5, 8).evidence.active);
    assert(tail(station, true, 6, .03, 3800., 4000., 3899., 8).evidence.active == mask);
    assert(!tail(station, true, 6, .03, 4000., 4000., 4000., 4).evidence.active);
    assert(!tail(station, true, 6, .03, 4000., 4000., 4000., 7).evidence.active);

    D13Descent committed = tail(station, true, 6, .03, 4000., 4000., 4000., 8);
    assert(committed.evidence.active == mask);
    double reference = committed.evidence.reference;
    d13_interrupted(&committed);
    assert(committed.evidence.active == mask && committed.evidence.reference == reference);
    assert(committed.integral.sustained && !committed.integral.count);
    D13Lane lane = {.descent = committed};
    assert(d13_start(&lane, 0, 2, 8));
    assert(!lane.descent.evidence.active && lane.descent.evidence.reference == 0.);
    assert(!lane.descent.integral.count && !lane.descent.samples && lane.descent.published[station] == 0.);
}

/* Change the demand of a single interior station without moving either
 * outer request. A .024 reduction in one measured acceleration leaves a
 * .00933 increment. An extra 900 N in the five-station demand is enough
 * to pass the corrected gate for this trace. */
static unsigned corrected(unsigned station, bool compensate, unsigned dip,
                          unsigned publications, double extra, bool kink)
{
    D13Descent s = {.confirm = D13_EXTRA, .integral = {
        .enabled = true, .sustained = true, .compensated = compensate}};
    F11Sense m = trim();
    F11Action a = {.command = m.feedback};
    double prior = 0.;
    for (unsigned k = 0; k < 8; ++k) {
        double loss = k ? 80.*(k-1) : 0.;
        if (kink && k == 7) loss = 700.;
        m.feedback.thrust[station] = 4000. - loss;
        double moment = 4.*(m.feedback.thrust[0] - m.feedback.thrust[3]);
        m.nav.omega[0] += (prior + moment)*.0025/4800.;
        prior = moment;
        double accel = F11_G - (24000. - loss)/2400. - (k == dip ? .024 : 0.);
        d13_observe_loss(&s, D13_ENDPOINT, &m, true, accel);
        assert(s.integral.points[k].total == 0.);
        if (k < 7) assert(!s.evidence.active);
        double change = (publications & (1u << k)) ? extra : 0.;
        a.command.thrust[1] = 4000. + change;
        d13_published(&s, &a);
        if (compensate && !s.evidence.active)
            assert(s.integral.points[k].total == 24000. + change);
    }
    return s.evidence.active;
}

static void compensation_limits(unsigned station)
{
    unsigned mask = 1u << station;
    /* At the first increment the mean of two adjacent demands matters.
     * Both orders must work. Taking their minimum or maximum fails one
     * of the two amplitudes below. */
    for (unsigned k = 0; k <= 1; ++k) {
        unsigned one = 1u << k;
        assert(corrected(station, false, 2, one, 1800., false) == 0);
        assert(corrected(station, true, 2, one, 1800., false) == mask);
        assert(corrected(station, true, 2, one, 900., false) == 0);
    }
    /* The last two increments require the lower of adjacent requests.
     * A demand published at the trial point cannot support its own test. */
    for (unsigned k = 6; k <= 7; ++k) {
        unsigned old = 1u << (k-2), recent = 1u << (k-1);
        assert(corrected(station, true, k, old | recent, 900., false) == mask);
        assert(corrected(station, true, k, old, 1800., false) == 0);
        assert(corrected(station, true, k, recent, 1800., false) == 0);
        assert(corrected(station, true, k, 1u << k, 1800., false) == 0);
    }
    /* The last drop is individually plausible, but incompatible with the
     * decay rate over the previous five intervals. */
    assert(corrected(station, false, 8, 0, 0., true) == mask);
    assert(corrected(station, true, 8, 0, 0., true) == 0);
}

static void malformed(void)
{
    F11Sense m = trim();
    F11Action out = {.limited = 77};
    F11Law law = {.steps = 5};
    F11Target target = {0};
    F11Effort w = {.divisor = {1., 1., 1., 1.}};
    for (unsigned j = 0; j < 7; ++j) {
        F11Effort invalid = w;
        if (j == 0) invalid.divisor[3] = NAN;
        if (j == 1) invalid.divisor[2] = 0.;
        if (j == 2) invalid.demand[0] = -1.;
        if (j == 3) invalid.demand[1] = INFINITY;
        if (j == 4) invalid.step = 7001.;
        if (j == 5) { invalid.step = 800.; invalid.previous[1] = -1.; }
        assert(!f11_control_effort(&law, &m, &target, j == 6 ? NULL : &invalid, &out));
        assert(law.steps == 5 && out.limited == 77);
    }
    D13Descent state = {0};
    state.evidence.active = 9;
    assert(!d13_control(&state, D13_LOCAL, &law, &m, &target, 0., &out));
    state.evidence.active = 1;
    assert(!d13_control(&state, D13_LOCAL, &law, &m, &target, 0., &out));
    assert(law.steps == 5 && out.limited == 77);
}

int main(void)
{
    for (unsigned j = 0; j <= 3; j += 3) {
        for (unsigned p = D13_NORMAL; p <= D13_ENDPOINT; ++p) exercise(j, p);
        for (unsigned f = 1; f <= 8; ++f) (void)sequence(j, D13_LOCAL, f);
        rolling_window(j, false, false);
        rolling_window(j, true, false);
        rolling_window(j, false, true);
        sustained_limits(j);
        compensation_limits(j);
    }
    coast_limits();
    malformed();
    puts("PASS mirrored local evidence, bounded allocation and adverse measurements");
    return 0;
}
