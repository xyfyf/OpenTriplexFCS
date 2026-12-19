/* SPDX-License-Identifier: GPL-3.0-or-later
 * One synthetic device chain, navigation state, controller and output gate.
 * No peer estimates, votes, fault table or terminal decision enter the law. */
#include "nodes.h"
#include "tilt_internal.h"

constexpr unsigned RUN = G12_RESET_N | G12_POWER | G12_WD | G12_CLOCK | G12_WCLOCK;

static bool reference(D13Lane *lane, unsigned frame, F11Target *target)
{
    unsigned phase;
    if (!m11_reference(frame, 62., target, &phase)) return false;
    target->path_n = lane->path;
    lane->path += F11_DT * target->speed;
    return true;
}

bool d13_start(D13Lane *lane, unsigned index, uint32_t generation, unsigned first)
{
    if (!lane || index >= N12_LANES || !generation || first >= M11_FRAMES) return false;
    *lane = D13Lane{.generation = generation, .index = index, .next = first};
    o10_reset(&lane->devices, index);
    v11_reset(&lane->vertical);
    /* A cold start knows the preloaded straight route and mission frame,
     * never a peer's filter, trim, law integrators or command history. */
    for (unsigned k = 0; k < first; ++k) {
        F11Target target;
        if (!reference(lane, k, &target)) return false;
    }
    G12State *guard = &lane->monitor;
    return lane->devices.initialized && !g12_drive(guard, 0) &&
           !g12_drive(guard, RUN | G12_MON) && !g12_drive(guard, RUN | G12_MON | G12_ARM) &&
           guard->fast.mode == G12_RUNNING && guard->independent.mode == G12_RUNNING;
}

static bool released(D13Lane *lane, unsigned flags, bool proposal)
{
    unsigned pins = RUN;
    if (!(flags & D13_VETO)) pins |= G12_MON;
    if (proposal) pins |= G12_REQ_A | G12_REQ_B;
    bool permit = false;
    for (unsigned slot = 0; slot < G12_PERIOD; ++slot) {
        if (slot == ((flags & D13_LATE_TASK) ? 32u : 20u)) lane->mark = !lane->mark;
        unsigned result = g12_drive(&lane->monitor, pins | (lane->mark ? static_cast<unsigned>(G12_DONE) : 0u));
        if (slot == G12_OPEN && (result & (G12_A | G12_B)) == (G12_A | G12_B)) permit = true;
    }
    return permit;
}

/* Reproducible stress stimulus for the readback encoders. Unsigned
 * arithmetic wraps at 32 bits. Inputs do not depend on a fault onset,
 * actuator effectiveness, the ballot or a peer process. */
static double error_sample(unsigned lane, unsigned tick, unsigned station)
{
    uint32_t x = UINT32_C(0xb7d1a683) ^ (lane + 1u)*UINT32_C(0x9e3779b9) ^
                 (tick + 1u)*UINT32_C(0x27d4eb2d) ^ (station + 1u)*UINT32_C(0x146be7ab);
    x ^= x >> 16;
    x *= UINT32_C(0x7feb352d);
    x ^= x >> 15;
    x *= UINT32_C(0x846ca68b);
    x ^= x >> 16;
    return (double)x*(2./4294967296.) - 1.;
}

/* The truth sample terminates here. Sensor faults and the common altitude
 * error affect measurements. No aircraft status or exact load is fed to
 * f11_control. This profile assumes still air and known nominal geometry. */
static bool observe(D13Lane *lane, const D13Sample *sample, F11Sense *sense)
{
    O10State *a = &lane->devices;
    C10Estimate *nav = &sense->nav;
    O10Truth local = sample->stimulus.body;
    unsigned tick = lane->ticks++;
    if (!(tick % 20u) && !a->bmp.busy && a->nav.p[0] > 3000.f) {
        lane->local_n += 2000.;
        a->nav.p[0] -= 2000.f;
    }
    local.p[0] -= lane->local_n;
    unsigned fault = sample->flags & D13_IMU ? O10_IMU_IO : O10_NORMAL;
    bool measured = o11_step_air(a, tick, &local, fault, sample->pressure_pa,
                                 nav->p, nav->v, nav->q, nav->omega);
    nav->p[0] += lane->local_n;
    nav->p[2] += sample->down_bias_m;
    nav->v[2] += sample->down_rate_bias_mps;
    lane->primary_down = measured ? nav->p[2] : 0.;
    lane->height_source = D13_PRIMARY;
    lane->quality = 0;
    lane->accel = 0.;
    if (sample->flags & D13_CHECK_HEIGHT) {
        /* Two synthetic reference channels. A common tracker and rate
         * source remain a dependency. No reference may validate itself
         * after an in-flight reboot with an unknown integral origin. */
        V11Pair pair = v11_instruments(tick, local.p[2] + sample->tracker_bias_m,
                                      local.v[2] + sample->doppler_bias_mps);
        if (sample->flags & D13_NO_TRACKER) pair.local_down_m.valid = false;
        if (measured && (sample->flags & D13_INERTIAL_GUARD) &&
            o11_down_accel(a, &lane->accel)) lane->quality = D13_ACCEL_VALID;
        unsigned options = sample->flags & (D13_RATE_GUARD | D13_DUAL_WINDOW);
        const double primary = nav->v[2];
        d13_height(lane, options, tick, measured, &pair, nav);
        if (lane->rate_enabled) {
            const V11Sample *z = &pair.local_down_m, *v = &pair.doppler_down_mps;
            const uint64_t stamp = (uint64_t)tick*V11_PERIOD_US;
            bool fresh = measured && lane->generation == 1u && (lane->quality & D13_ACCEL_VALID) &&
                         (options & D13_DUAL_WINDOW) && z->valid && v->valid &&
                         z->domain == 1u && v->domain == 2u && z->frame == tick && v->frame == tick &&
                         z->time_us == stamp && v->time_us == stamp;
            bool trusted = lane->height_source == D13_PRIMARY && lane->quality == D13_ACCEL_VALID;
            D13RateSample observation = {tick, fresh, trusted, primary, v->value, z->value, lane->accel};
            d13_rate_backup(&lane->backup, observation);
        }
        if (lane->descent.coast.enabled)
            d13_coast(&lane->descent.coast,
                      lane->generation == 1u && measured && (lane->quality & D13_ACCEL_VALID),
                      lane->height_source != D13_UNAVAILABLE && !lane->vertical.fault,
                      &pair, lane->accel);
    }
    if (!measured) return false;
    sense->feedback = sample->stimulus.actual;
    sense->mass = 2400.;
    sense->density = 1.225;
    sense->winding = .5;
    double force[3], ned[3], air[3];
    for (unsigned j = 0; j < 3; ++j) force[j] = a->imu.a[j] - a->nav.ba[j];
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        double raw = sense->feedback.thrust[j];
        if (lane->noise_n)
            raw = bound(raw + lane->noise_n*error_sample(lane->index, tick, j), 0., 7000.);
        double thrust = round(raw * 2.) * .5;
        double tilt = bound(round(sense->feedback.tilt[j] * 20000.) / 20000., 0., F11_HALF_PI);
        sense->feedback.thrust[j] = thrust;
        sense->feedback.tilt[j] = tilt;
        force[0] -= thrust * rm11_sin(tilt) / sense->mass;
        force[2] += thrust * rm11_cos(tilt) / sense->mass;
    }
    rotate11(nav->q, force, false, ned);
    lane->support += .12 * (-ned[2] / F11_G - lane->support);
    sense->wing_fraction = lane->support;
    if (a->now - a->differential.us > 15000u) return false;
    rotate11(nav->q, nav->v, true, air);
    double forward = fmax(0., air[0]);
    double pitot = sqrt(2. * fmax(0., a->differential.pa) / sense->density);
    sense->speed = forward + smooth(forward, 3., 8.) * (pitot - forward);
    return true;
}

unsigned d13_tick(D13Lane *lane, const D13Sample *sample, N12Packet out[2])
{
    if (!lane || !sample || !out || !lane->generation || lane->index >= N12_LANES ||
        lane->policy > D13_ENDPOINT ||
        (lane->noise_n && lane->noise_n != 5 && lane->noise_n != 25 && lane->noise_n != 50) ||
        (lane->descent.coast.enabled &&
         (lane->policy < D13_DIRECT || !(sample->flags & D13_DUAL_WINDOW))) ||
        (lane->rate_enabled && (!lane->descent.coast.control || !lane->descent.coast.enabled)) ||
        sample->frame >= M11_FRAMES || lane->next != sample->frame || sample->flags > 511u ||
        ((sample->flags & D13_DUAL_WINDOW) && !(sample->flags & D13_INERTIAL_GUARD)) ||
        ((sample->flags & D13_INERTIAL_GUARD) && !(sample->flags & D13_RATE_GUARD)) ||
        (!(sample->flags & D13_CHECK_HEIGHT) &&
         ((sample->flags & (D13_NO_TRACKER | D13_RATE_GUARD)) ||
          sample->tracker_bias_m != 0. || sample->doppler_bias_mps != 0.)) ||
        !valid(sample->pressure_pa, 0., 20000.) || !valid(sample->down_bias_m, -10., 10.) ||
        !valid(sample->tracker_bias_m, -10., 10.) ||
        !valid(sample->down_rate_bias_mps, -1., 1.) || !valid(sample->doppler_bias_mps, -1., 1.) ||
        !f11_bounds(&sample->stimulus.actual)) return D13_INVALID;
    F11Target target;
    if (!reference(lane, lane->next, &target)) return D13_INVALID;
    lane->next++;
    /* The complete synthetic mission is preloaded. Differentiate only
     * its requested climb, never a future measurement or plant state.
     * A first-order lag reduces the jump at cubic trajectory boundaries. */
    if (sample->flags & D13_FEED_FORWARD) {
        F11Target future = target;
        unsigned phase;
        if (lane->next < M11_FRAMES && !m11_reference(lane->next, 62., &future, &phase))
            return D13_INVALID;
        double requested = bound((future.climb - target.climb) / F11_DT, -.5, .5);
        lane->climb_accel += .10 * (requested - lane->climb_accel);
        /* Settle the idle tail before it reaches subnormal arithmetic.
         * This threshold corresponds to 2.4e-11 N at nominal mass. */
        if (requested == 0. && fabs(lane->climb_accel) < 1.e-14) lane->climb_accel = 0.;
    } else lane->climb_accel = 0.;
    F11Sense sense = {};
    F11Action action = {};
    F11Law trial = lane->law;
#if defined(OT_RATE_PID) && OT_RATE_PID
    ot_rate_frame(&trial.rate, sample->frame);
#endif
    bool measured = observe(lane, sample, &sense);
    D13Descent attempt = lane->descent;
    /* Keep the original velocity in the published packet and in the
     * allocation recheck. Only the active vertical demands may use it. */
    attempt.use_rate = lane->rate_enabled && lane->backup.ready && measured &&
                       lane->height_source == D13_UNAVAILABLE;
    attempt.local_rate = attempt.use_rate ? lane->backup.output : 0.;
    if (measured && lane->policy) {
        double accel = 0.;
        bool fresh = o11_down_accel(&lane->devices, &accel);
        d13_observe_loss(&attempt, lane->policy, &sense, fresh, accel);
    }
    bool computed = measured &&
                    d13_control(&attempt, lane->policy, &trial, &sense, &target,
                                lane->climb_accel, &action) &&
                    f11_recheck(&sense, &action);
    bool grant = released(lane, sample->flags, computed);
    if (lane->policy && (!grant || !computed)) d13_interrupted(&lane->descent);
    if (!measured) return D13_SENSOR;
    if (!computed) return D13_CONTROL;
    if (grant || !attempt.evidence.active) lane->law = trial;
    if (!grant) return D13_INHIBITED;
    lane->limited = action.limited;
    M11Offer offer = {.command = action.command, .nav = sense.nav,
                      .density = sense.density, .speed = sense.speed};
    N12Origin origin = {lane->generation, sample->frame,
                        sample->frame * N12_PERIOD_US + N12_RELEASE_US, lane->index, 0};
    for (unsigned path = 0; path < N12_PATHS; ++path) {
        origin.path = path;
        if (!n12_pack(&origin, &offer, out + path)) return D13_INVALID;
    }
    if (lane->policy) {
        d13_published(&attempt, &action);
        lane->descent = attempt;
    }
    return D13_SENT;
}
