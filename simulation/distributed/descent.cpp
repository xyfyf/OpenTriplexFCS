/* SPDX-License-Identifier: GPL-3.0-or-later
 * Optional, low-speed SIL experiment. This module consumes only local
 * estimates, quantized feedback and successful publications. No event
 * mask, true body state, remote vote, receiver command or future sample. */
#include "nodes.h"
#include "tilt_internal.h"

static const unsigned outer[2] = {0, 3};

/* Pair validity comes from the lane's existing height checks. During a
 * short outage carry the last accepted, quantized pair using fresh local
 * specific force. Never clear a fault or substitute into published nav. */
void d13_coast(D13Coast *s, bool fresh, bool paired, const V11Pair *pair, double accel)
{
    s->used = s->adjusted = false;
    s->local_down = 0.;
    if (!s->enabled) return;
    if (fresh && fabs(accel) < 35.) {
        if (paired && pair && pair->local_down_m.valid && pair->doppler_down_mps.valid) {
            s->down = pair->local_down_m.value;
            s->velocity = pair->doppler_down_mps.value;
            s->accel = accel;
            s->age = 0;
            s->valid = true;
            return;
        }
        if (s->valid && s->age < D13_COAST_FRAMES) {
            double next = s->velocity + .5*F11_DT*(s->accel + accel);
            s->down += .5*F11_DT*(s->velocity + next);
            s->velocity = next;
            s->accel = accel;
            s->age++;
            return;
        }
    }
    *s = D13Coast{.enabled = true, .control = s->control};
}

static bool constrain(const D13Coast *c, double down)
{
    return c->enabled && c->valid && c->age && fabs(down - c->down) > .15;
}

/* Use the local vertical solution once, at confirmation. This heuristic
 * trades duration against yaw drift. It does not predict a safe touchdown.
 * The assumed plane is 0.75 m below the origin of this synthetic route. */
static double descent_rate(double down, double velocity)
{
    const double height = bound(.75 - down, .25, 40.);
    const double a = .021, b = .036, budget = .25, acceleration = 1.55;
    const double t = (sqrt(b*b*velocity*velocity + 4.*a*(b*height + budget))
                      - b*velocity) / (2.*a);
    const double remaining = t*t - 2.*(height - velocity*t)/acceleration;
    return bound(velocity + acceleration*(t - sqrt(fmax(0., remaining))), 1.1, 3.8);
}

static bool declining(double measured, double last, double lower_request, bool guard_start)
{
    /* Hypothetical first-order response to the lower of two published
     * requests. A receiver may have held or voted for another source. */
    double alpha = lower_request > last ? .019 : .222;
    double floor = last + (lower_request - last)*alpha;
    /* Uncertainty in both consecutive encoder readings. The assumed
     * 50 N plus half a count is independent of the actual noise setting. */
    double margin = guard_start ? (2. - alpha)*50.25 : 0.;
    return lower_request >= 1500. && last > 800. && measured < .99*last &&
           measured > .75*last && floor - measured > 32. + margin;
}

/* Evaluate both sides over the same full rolling interval. For each side
 * propagate a lower response from the earlier encoder minus its assumed
 * error. No knowledge of the injected plant time constant enters the test. */
enum { POINTS = D13_EXTRA + 2 };

/* The ARM diagnostics address these two internal helpers by ELF name. */
static double response_fraction(double ratio, unsigned n) __asm__("response_fraction");
static bool common_decay(const D13Interval *w[POINTS], unsigned side) __asm__("common_decay");

static bool deficient(const D13Interval *window[POINTS], unsigned side, bool compensate)
{
    const double eps = 50.25;
    double initial = window[1]->reading[side], lower = initial - eps;
    for (unsigned i = 2; i < POINTS; ++i) {
        const D13Interval *before = window[i-1], *current = window[i];
        double demand = fmin(window[i-2]->sent[side], before->sent[side]);
        double p = before->reading[side], q = current->reading[side];
        if (demand < 1500. || p <= 800. || current->reading[1-side] <= 800. ||
            q - eps >= .982*(p + eps) || q + eps <= .775*(p - eps)) return false;
        if (i == 2) {
            double alpha = demand > p ? .019 : .222;
            double deficit = p + alpha*(demand - p) - q;
            double delta = current->accel - before->accel;
            if (compensate) {
                /* At the beginning of the completed window, estimate what
                 * the other five stations delivered by the midpoint of
                 * adjacent requests. This can overestimate lift. The two
                 * final tests below instead take the smaller request. */
                double old = window[0]->total - window[0]->sent[side];
                double recent = before->total - before->sent[side];
                double ratio = window[POINTS-2]->reading[side]/initial;
                double step = response_fraction(ratio, POINTS-3);
                delta += step*((.5*(old + recent) + p)/2400. - (F11_G - before->accel));
            }
            if (delta <= .015 && deficit <= 32. + (2. - alpha)*eps) return false;
        }
        lower += (demand - lower)*(demand > lower ? .019 : .222);
    }
    double last = window[POINTS-1]->reading[side];
    return initial - last > 2.*eps + 32. && lower - last > eps + 32.;
}

/* Positive, bounded ratios and integer exponents in [1, 6]. Compare
 * endpoints without logarithms or a platform-dependent fractional pow. */
static double power_n(double ratio, unsigned n)
{
    double value = ratio;
    for (unsigned i = 1; i < n; ++i) value *= ratio;
    return value;
}

static bool common_decay(const D13Interval *w[POINTS], unsigned side)
{
    const double eps = 50.25;
    double lower[D13_EXTRA+1] = {0.}, upper[D13_EXTRA+1] = {0.};
    for (unsigned n = 1; n <= D13_EXTRA; ++n) {
        lower[n] = power_n(.775, n);
        upper[n] = power_n(.982, n);
        for (unsigned j = n+1; j < POINTS; ++j) {
            double a = w[j-n]->reading[side], b = w[j]->reading[side];
            if (!(a > eps && b > eps)) return false;
            lower[n] = fmax(lower[n], (b-eps)/(a+eps));
            upper[n] = fmin(upper[n], (b+eps)/(a-eps));
        }
        if (lower[n] > upper[n]) return false;
    }
    /* Intersect the implied per-step ratios across all 21 point pairs.
     * lower[p]^(1/p) <= upper[q]^(1/q) is equivalent for positive bounds. */
    for (unsigned p = 1; p <= D13_EXTRA; ++p)
        for (unsigned q = 1; q <= D13_EXTRA; ++q)
            if (power_n(lower[p], q) > power_n(upper[q], p)) return false;
    return true;
}

/* Clamp the inferred response fraction to [.018,.225]. The decay estimate
 * spans four or five intervals already in the local history. */
static double response_fraction(double ratio, unsigned n)
{
    double lo = .775, hi = .982;
    for (unsigned i = 0; i < 48; ++i) {
        double mid = .5*(lo+hi);
        if (power_n(mid, n) < ratio) lo = mid;
        else hi = mid;
    }
    return 1. - .5*(lo+hi);
}

/* A brief loss can leave a cumulative deficit after recovery. Require
 * two recent increases in downward acceleration. Also abstain if the
 * opposite rotor contradicts the lane's own demand history. Both are
 * consistency tests, not independent observations of receiver output. */
static bool still_declining(const D13Interval *w[POINTS], unsigned other, bool compensate)
{
    unsigned side = 1u - other;
    if (compensate && !common_decay(w, side)) return false;
    for (unsigned i = POINTS-2; i < POINTS; ++i) {
        const D13Interval *p = w[i-2], *q = w[i-1];
        double increment = w[i]->accel - q->accel;
        if (compensate) {
            /* Approximate how the five remaining stations might mask a
             * loss. The total is this lane's published request. Neither
             * delivery nor equal actuator time constants are observed. */
            double other_n = fmin(p->total - p->sent[side], q->total - q->sent[side]);
            double ratio = q->reading[side]/w[1]->reading[side];
            double delta = (other_n + q->reading[side])/2400. - (F11_G - q->accel);
            increment += response_fraction(ratio, i-2)*delta;
        }
        if (!(increment > .015)) return false;
    }
    const double eps = 50.25;
    double bound_n = w[1]->reading[other] - eps;
    for (unsigned i = 2; i < POINTS; ++i) {
        double sent_n = fmin(w[i-2]->sent[other], w[i-1]->sent[other]);
        bound_n += (sent_n - bound_n)*(sent_n > bound_n ? .019 : .222);
    }
    return w[POINTS-1]->reading[other] + eps >= bound_n;
}

static void accumulated(D13Integral *h, D13Evidence *e, const F11Sense *m,
                        double moment, double error, bool low)
{
    D13Interval *p = &h->points[h->cursor];
    *p = D13Interval{.reading = {m->feedback.thrust[0], m->feedback.thrust[3]},
                       .rate = m->nav.omega[0], .moment = moment, .accel = e->accel,
                       .error = error, .fresh = e->accel_valid != 0, .low_speed = low};
    /* cursor addresses the trial point until the output gate allows
     * publication. No partially committed proposal can become an anchor. */
    if (h->count < POINTS-1) return;
    const D13Interval *w[POINTS];
    for (unsigned i = 0; i < POINTS; ++i) w[i] = &h->points[(h->cursor + 1 + i) % POINTS];
    if (!w[1]->fresh) return;
    double sum = 0., impulse = 0.;
    for (unsigned i = 2; i < POINTS; ++i) {
        if (!w[i]->fresh || !w[i]->low_speed || fabs(w[i]->error) >= .150) return;
        sum += w[i]->error;
        impulse += w[i-1]->moment + w[i]->moment;
    }
    if (fabs(sum) > .070 * static_cast<double>(D13_EXTRA)) return;
    bool left = deficient(w, 0, h->compensated), right = deficient(w, 1, h->compensated);
    if (left == right) return;
    if (h->sustained && !still_declining(w, left ? 1u : 0u, h->compensated)) return;
    e->candidate = left ? 1u : 8u;
    e->count = D13_EXTRA;
    e->predicted = .5*F11_DT*impulse/inertia[0];
    e->observed = p->rate - w[1]->rate;
}

static void confirm(D13Descent *state, unsigned policy, const F11Sense *m)
{
    D13Evidence *e = &state->evidence;
    unsigned required = state->confirm == D13_EXTRA ? D13_EXTRA : D13_CONFIRM;
    double sign = e->candidate == 1u ? 1. : -1.;
    double tolerance = state->integral.enabled ? .0018 : .0013;
    if (e->count < required || !(sign*e->predicted < -.0016 && sign*e->observed < -.0007 &&
        fabs(e->predicted - e->observed) < tolerance)) return;
    e->active = e->candidate;
    if (policy == D13_ISOLATE) return;
    double down = m->nav.p[2];
    D13Coast *c = &state->coast;
    if (constrain(c, down)) {
        /* A 30 mm neighborhood is an assumption, not a proven bound. */
        down = bound(down, c->down - .03, c->down + .03);
        c->used = true;
    }
    e->reference = descent_rate(down, state->use_rate ? state->local_rate : m->nav.v[2]);
}

void d13_observe_loss(D13Descent *state, unsigned policy, const F11Sense *m,
                      bool accel_valid, double accel)
{
    D13Evidence prior = state->evidence;
    D13Evidence *e = &state->evidence;
    *e = D13Evidence{.active = prior.active, .reference = prior.reference};
    if (prior.active || policy == D13_NORMAL) return;

    const F11Actuators *readback = &m->feedback;
    double rotor[3] = {0.}, ned[3], moment = 0.;
    bool low = m->speed < 3.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        double angle = readback->tilt[j], force = readback->thrust[j];
        double sn = rm11_sin(angle), cs = rm11_cos(angle);
        if (angle > .035) low = false;
        rotor[0] += force * sn / m->mass;
        rotor[2] -= force * cs / m->mass;
        moment += force * (-station_y[j]*cs - reaction[j]*sn);
    }
    double discrepancy = 0.;
    if (accel_valid && fabs(accel) < 35.) {
        rotate11(m->nav.q, rotor, false, ned);
        e->accel_valid = 1;
        e->accel = accel;
        discrepancy = accel - (F11_G + ned[2]);
        e->error = fabs(discrepancy);
    }
    if (state->integral.enabled) {
        accumulated(&state->integral, e, m, moment, discrepancy, low);
        confirm(state, policy, m);
        return;
    }
    for (unsigned side = 0; side < 2; ++side) {
        unsigned j = outer[side];
        double now = readback->thrust[j];
        double floor = fmin(state->older[side], state->published[j]);
        bool start = state->windowed && prior.candidate != (1u << j);
        bool opposite = !state->windowed || readback->thrust[outer[1-side]] > 800.;
        if (low && opposite && e->accel_valid && e->error < (state->windowed ? .150 : .070) &&
            state->samples >= 2 && declining(now, state->measured[side], floor, start))
            e->candidate |= 1u << j;
        state->measured[side] = now;
    }
    /* A second suspect or a change of side invalidates the accumulated
     * evidence. The sign reverses across the aircraft centerline. */
    if (e->candidate == 1u || e->candidate == 8u) {
        if (e->candidate == prior.candidate) {
            e->predicted = prior.predicted;
            e->observed = prior.observed;
            e->count = prior.count;
        }
        state->error_sum = (e->count ? state->error_sum : 0.) + discrepancy;
        e->count++;
        e->predicted += .5*F11_DT*(moment + state->moment)/inertia[0];
        e->observed += m->nav.omega[0] - state->rate;
        bool consistent = !state->windowed || fabs(state->error_sum) <= .070*e->count;
        if (consistent) confirm(state, policy, m);
    } else {
        e->candidate = 0;
        state->error_sum = 0.;
    }
    state->rate = m->nav.omega[0];
    state->moment = moment;
}

void d13_published(D13Descent *state, const F11Action *action)
{
    D13Integral *h = &state->integral;
    if (h->enabled && !state->evidence.active) {
        for (unsigned k = 0; k < 2; ++k)
            h->points[h->cursor].sent[k] = action->command.thrust[outer[k]];
        if (h->compensated) {
            double total = 0.;
            for (unsigned j = 0; j < F11_STATIONS; ++j) total += action->command.thrust[j];
            h->points[h->cursor].total = total;
        }
        h->cursor = (h->cursor + 1) % POINTS;
        if (h->count < POINTS-1) h->count++;
    }
    for (unsigned k = 0; k < 2; ++k) state->older[k] = state->published[outer[k]];
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        state->published[j] = action->command.thrust[j];
    if (state->samples < 2) state->samples++;
}

void d13_interrupted(D13Descent *state)
{
    /* An interruption cannot undo a prior latch or widen the local box.
     * A process restart is different and discards all history. */
    state->samples = 0;
    state->integral.cursor = state->integral.count = 0;
    state->error_sum = 0.;
    state->evidence = D13Evidence{.active = state->evidence.active,
                                     .reference = state->evidence.reference};
}

bool d13_control(D13Descent *state, unsigned policy, F11Law *law, F11Sense *m,
                 const F11Target *target, double climb_accel, F11Action *action)
{
    unsigned lost = state->evidence.active;
    if (policy > D13_ENDPOINT || m->unavailable ||
        (lost && (policy == D13_NORMAL || (lost != 1u && lost != 8u)))) return false;
    m->unavailable = lost;
    D13Coast *c = &state->coast;
    if (!lost && c->control && constrain(c, m->nav.p[2])) {
        /* Optional pre-confirmation bound on the local tracking demand.
         * Preserve the unmodified navigation packet and source warning.
         * A local copy prevents this choice from changing the voter input. */
        F11Sense local = *m;
        c->adjusted = true;
        c->local_down = bound(m->nav.p[2], c->down - .03, c->down + .03);
        local.nav.p[2] = c->local_down;
        return f11_control_profile(law, &local, target, climb_accel, action);
    }
    if (!lost || policy == D13_ISOLATE)
        return f11_control_profile(law, m, target, climb_accel, action);

    /* Restricted to the original synthetic, zero-CG, straight route.
     * The existing QR allocator and its independent recheck stay in use. */
    const double *rate = m->nav.omega;
    double rpy[3], reference = state->evidence.reference;
    if (!valid(reference, 1.1, 3.8) || m->mass != 2400. || target->course != 0. ||
        target->course_rate != 0. || m->cg[0] != 0. || m->cg[1] != 0. || m->cg[2] != 0.)
        return false;
    euler11(m->nav.q, rpy);
    double direction = smooth(m->speed, 12., 32.);
    double yaw = inertia[2]*(-(1.08 + 2.72*direction)*rpy[2]
                             - (1.8 + 1.4*direction)*rate[2])
                 + (inertia[1] - inertia[0])*rate[0]*rate[1];
    const double speed = state->use_rate ? state->local_rate : m->nav.v[2];
    if (state->use_rate && !valid(speed, -15., 15.)) return false;
    double az = bound(2.*(speed - reference), -2., 0.);
    double sign = lost == 1u ? 1. : -1.;
    F11Effort w = {.divisor = {1., .4, .4, 200.}};
    w.demand[0] = bound(m->mass*(F11_G + az), 0., 23500.);
    w.demand[1] = inertia[0]*(-36.*rpy[0] - 10.*rate[0]);
    w.demand[2] = inertia[1]*(-36.*rpy[1] - 10.*rate[1]);
    /* Static two-axis frontier at the origin. It shapes the request only.
     * The yaw residual can remain large and is reported without rescaling. */
    w.demand[3] = sign*fmin(sign*yaw, (116./825.)*(w.demand[0] - 21000.));
    if (policy >= D13_LOCAL) {
        w.step = D13_STEP_N;
        for (unsigned j = 0; j < F11_STATIONS; ++j) w.previous[j] = state->published[j];
    }
    return f11_control_effort(law, m, target, &w, action);
}
