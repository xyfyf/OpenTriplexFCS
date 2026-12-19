/* SPDX-License-Identifier: GPL-3.0-or-later
 * Deterministic, open-loop C++20 estimator comparison. The synthetic instrument
 * stream is generated before selecting which observations the build supports.
 * SI units, local NED, body FRD, quaternion [w,x,y,z]. No hardware I/O. */
#include "nav15.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef OT_NAV_DIM
#define OT_NAV_DIM 15
#endif
#if OT_NAV_DIM == 15
typedef Nav15 State;
#define initialize nav15_init
#else
#include "eskf.h"
typedef EkfState State;
#define initialize ot_ekf_init
#endif

constexpr unsigned HZ = 200, FRAMES = 24 * HZ, LOSS = 10 * HZ, RETURN = 14 * HZ, SETTLE = 16 * HZ;
constexpr double SPEED = 18.;
enum { STRAIGHT, TURN, OUTAGE, NO_RANGE, HARD_IRON, SPIKES, CASES };
static const char *const names[CASES] = {"straight", "turn",      "gnss_gap",
                                         "no_range", "hard_iron", "spikes"};
static const NavOrigin home = {300000000, 1000000000, 0, .8660254f, 101325, {24, 1, 39}};
static const double wind[2] = {2., -1.5}, terrain = 2., density = 1.225;

typedef struct {
    double p[3], v[3], a[3], q[4], w[3], body[3][3];
} Truth;
typedef struct {
    NavInput core;
    Pressure pitot;
    int32_t range_mm; /* zero for an absent observation */
    bool have_pitot;
} InstrumentFrame;

/* Straight north or a horizontal circle with independent heave and attitude
 * excitation. The trajectory is prescribed without a flight controller. */
static Truth trajectory(double t, bool turn)
{
    const double rate = turn ? .32 : 0., yaw = rate * t;
    const double roll = turn ? .23 * sin(.9 * t) : 0., rd = turn ? .207 * cos(.9 * t) : 0.;
    const double pitch = turn ? .14 * sin(.67 * t) : 0., pd = turn ? .0938 * cos(.67 * t) : 0.;
    const double cy = cos(yaw), sy = sin(yaw), cp = cos(pitch), sp = sin(pitch);
    const double cr = cos(roll), sr = sin(roll);
    const double a = cos(.5 * roll), b = sin(.5 * roll), c = cos(.5 * pitch), d = sin(.5 * pitch);
    const double e = cos(.5 * yaw), f = sin(.5 * yaw);
    Truth x = {.v = {SPEED * cy, SPEED * sy, 0.},
               .a = {-SPEED * rate * sy, SPEED * rate * cy, 0.},
               .q = {a * c * e + b * d * f, b * c * e - a * d * f, a * d * e + b * c * f,
                     a * c * f - b * d * e},
               .w = {rd - rate * sp, pd * cr + rate * cp * sr, -pd * sr + rate * cp * cr},
               .body = {{cp * cy, cp * sy, -sp},
                        {sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp},
                        {cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp}}};
    if (turn) {
        x.p[0] = SPEED * sy / rate;
        x.p[1] = SPEED * (1. - cy) / rate;
        x.p[2] = 1.4 * (cos(.57 * t) - 1.);
        x.v[2] = -1.4 * .57 * sin(.57 * t);
        x.a[2] = -1.4 * .57 * .57 * cos(.57 * t);
    } else
        x.p[0] = SPEED * t;
    return x;
}

static double dot(const double x[3], const double y[3])
{
    return x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
}

/* Uniform bounded noise. Draw the same samples even when withholding a fix. */
static double noise(uint32_t *seed)
{
    uint32_t x = *seed;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *seed = x;
    return (double)(x >> 8) / 8388608. - 1.;
}

static InstrumentFrame instruments(unsigned mode, unsigned k, const Truth *x, uint32_t *seed)
{
    const double ba[3] = {.018, -.013, .024}, bg[3] = {.0008, -.0004, .001};
    const double field[3] = {24., 1., 39.}, iron[3] = {.9, -.6, .5};
    Truth mid = trajectory(((double)k - .5) / HZ, mode != STRAIGHT);
    mid.a[2] -= 9.80665;
    InstrumentFrame z = {};
    NavInput *u = &z.core;
    uint32_t ts = k * 5000u;
    u->imu.us = ts;
    for (unsigned i = 0; i < 3; ++i) {
        u->imu.a[i] = (float)(dot(mid.body[i], mid.a) + ba[i] + .024 * noise(seed));
        u->imu.w[i] = (float)(mid.w[i] + bg[i] + .0005 * noise(seed));
    }
    if (k % 4u == 0) {
        u->valid |= OBS_BARO;
        u->baro.us = ts;
        u->baro.pa = (float)(home.p0 * (1. + (x->p[2] + .07 * noise(seed)) / 8434.5));
        const double air[3] = {x->v[0] - wind[0], x->v[1] - wind[1], x->v[2]};
        double forward = fmax(0., dot(x->body[0], air));
        z.have_pitot = true;
        z.pitot.us = ts;
        z.pitot.pa = (float)(.5 * density * forward * forward + .6 * noise(seed));
    }
    if (k % 5u == 0) {
        u->valid |= OBS_MAG;
        u->mag.us = ts;
        for (unsigned i = 0; i < 3; ++i)
            u->mag.ut[i] = (float)(dot(x->body[i], field) + .1 * noise(seed) +
                                   (mode == HARD_IRON ? iron[i] : 0.));
    }
    if (k % 10u == 0) {
        double slant = (terrain - x->p[2]) / x->body[2][2] + .01 * noise(seed);
        if (mode != NO_RANGE)
            z.range_mm = (int32_t)lround(1000. * slant);
    }
    if (k % 20u == 0) {
        if (mode != OUTAGE || k < LOSS || k >= RETURN)
            u->valid |= OBS_GPS;
        NavPvt *g = &u->gps;
        g->fix = 3;
        g->sv = 12;
        g->local_us = ts;
        g->tow_ms = (604799000u + k * 5u) % 604800000u;
        g->hacc_mm = 300;
        g->vacc_mm = 400;
        g->lat_e7 = home.lat0 + (int32_t)lround((x->p[0] + .1 * noise(seed)) / .011131949);
        g->lon_e7 =
            home.lon0 + (int32_t)lround((x->p[1] + .1 * noise(seed)) / (.011131949 * home.cos_lat));
        g->msl_mm = (int32_t)lround(-1000. * (x->p[2] + .14 * noise(seed)));
        for (unsigned i = 0; i < 3; ++i)
            g->vel_mm_s[i] = (int32_t)lround(1000. * (x->v[i] + .024 * noise(seed)));
    }
    if (mode == SPIKES) {
        if (k == 5 * HZ)
            u->baro.pa += 1000.f;
        if (k == 6 * HZ)
            u->mag.ut[0] += 50.f;
        if (k == 7 * HZ)
            u->gps.lat_e7 += 15000;
        if (k == 8 * HZ)
            z.range_mm += 8000;
        if (k == 9 * HZ)
            z.pitot.pa += 500.f;
    }
    return z;
}

/* Non-cryptographic input fingerprint over varying sensor words and masks.
 * Exclude compiler padding and unsupported-state decisions. */
static uint32_t bits(float value)
{
    uint32_t u;
    static_assert(sizeof u == sizeof value, "32-bit sensor floats");
    memcpy(&u, &value, sizeof u);
    return u;
}

static uint32_t fingerprint(uint32_t h, const InstrumentFrame *s)
{
    const NavInput *u = &s->core;
    const NavPvt *g = &u->gps;
    const uint32_t data[] = {u->imu.us,
                             u->valid,
                             bits(u->baro.pa),
                             (uint32_t)s->range_mm,
                             bits(s->pitot.pa),
                             bits(u->imu.a[0]),
                             bits(u->imu.a[1]),
                             bits(u->imu.a[2]),
                             bits(u->imu.w[0]),
                             bits(u->imu.w[1]),
                             bits(u->imu.w[2]),
                             bits(u->mag.ut[0]),
                             bits(u->mag.ut[1]),
                             bits(u->mag.ut[2]),
                             g->tow_ms,
                             (uint32_t)g->lat_e7,
                             (uint32_t)g->lon_e7,
                             (uint32_t)g->msl_mm,
                             (uint32_t)g->vel_mm_s[0],
                             (uint32_t)g->vel_mm_s[1],
                             (uint32_t)g->vel_mm_s[2]};
    for (unsigned i = 0; i < sizeof data / sizeof data[0]; ++i)
        h = (h ^ data[i]) * UINT32_C(16777619);
    return h;
}

static bool advance(State *s, const InstrumentFrame *z)
{
#if OT_NAV_DIM == 15
    return nav15_step(s, &z->core);
#else
    EkfInput in = {.core = z->core,
                   .range_us = z->core.imu.us,
                   .range_m = .001 * z->range_mm,
                   .have_range = z->range_mm != 0};
#if OT_NAV_DIM == 24
    in.pitot = z->pitot;
    in.have_pitot = z->have_pitot;
    in.rho = density;
#endif
    return ot_ekf_step(s, &in);
#endif
}

/* Check the expected group at the injected instant. An equal number of
 * rejections on other frames must not hide acceptance of a bad sample. */
static bool decisions(const State *s, unsigned mode, unsigned k)
{
    unsigned expected = 0;
    if (k % 4u == 0)
        expected |= OBS_BARO;
    if (k % 5u == 0)
        expected |= OBS_MAG;
    if (k % 20u == 0 && (mode != OUTAGE || k < LOSS || k >= RETURN))
        expected |= OBS_GPS;
#if OT_NAV_DIM != 15
    if (k % 10u == 0 && mode != NO_RANGE)
        expected |= 1u << EKF_RANGE;
#endif
#if OT_NAV_DIM == 24
    /* First fix at 0.1 s. During the gap the 9.9 s fix expires after 10.2 s. */
    if (k % 4u == 0) {
        bool inhibited = k < 20u || (mode == OUTAGE && k > LOSS + 40u && k < RETURN);
        if (inhibited != (s->reason[EKF_PITOT] == EKF_INHIBITED))
            return false;
        if (!inhibited)
            expected |= 1u << EKF_PITOT;
    }
#endif
    if (mode == SPIKES && k % HZ == 0 && k >= 5 * HZ && k <= 9 * HZ)
        expected &= ~(1u << (k / HZ - 5u));
    return s->fresh == expected;
}

/* Independent unpivoted LDL^T check of every posterior. A minimum pivot
 * is order- and unit-dependent, so it only diagnoses numerical failures. */
static bool covariance(const State *s, double *minimum)
{
    double l[OT_NAV_DIM][OT_NAV_DIM] = {{}}, d[OT_NAV_DIM];
    for (unsigned i = 0; i < OT_NAV_DIM; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            double p = s->cov[i][j];
            if (!isfinite(p) || p != s->cov[j][i])
                return false;
            for (unsigned k = 0; k < j; ++k)
                p -= l[i][k] * d[k] * l[j][k];
            if (i == j) {
                if (!(p > 0.) || !isfinite(p))
                    return false;
                d[i] = p;
                *minimum = fmin(*minimum, p);
            } else
                l[i][j] = p / d[j];
        }
    }
    return true;
}

typedef struct {
    double position, velocity, angle, peak, gap, recovery;
    double ground, air[2], min_pivot;
    unsigned first_fix, inhibited;
    uint32_t hash;
} Score;

static double square(double x)
{
    return x * x;
}

static bool score(Score *r, const State *s, const Truth *x, unsigned k)
{
    if (!covariance(s, &r->min_pivot))
        return false;
    double p = 0., v = 0., q = 0., norm = 0.;
    for (unsigned i = 0; i < 3; ++i) {
        p += square(s->p[i] - x->p[i]);
        v += square(s->v[i] - x->v[i]);
    }
    for (unsigned i = 0; i < 4; ++i) {
        q += s->q[i] * x->q[i];
        norm += square(s->q[i]);
    }
    if (!isfinite(p) || !isfinite(v) || !(fabs(norm - 1.) < .0001))
        return false;
    r->angle += square(2. * acos(fmin(1., fabs(q) / sqrt(norm))));
    r->position += p;
    r->velocity += v;
    r->peak = fmax(r->peak, p);
    if (k >= LOSS && k < RETURN)
        r->gap += p;
    if (k >= RETURN && k < SETTLE)
        r->recovery += p;
    if (k >= RETURN && (s->fresh & OBS_GPS) && !r->first_fix)
        r->first_fix = k;
#if OT_NAV_DIM != 15
    if (!isfinite(s->terrain))
        return false;
    r->ground += square(s->terrain - terrain);
#endif
#if OT_NAV_DIM == 24
    for (unsigned i = 0; i < 2; ++i) {
        if (!isfinite(s->wind[i]))
            return false;
        r->air[i] += square(s->wind[i] - wind[i]);
    }
#endif
    return true;
}

/* Unsupported outputs remain empty. All RMSEs include startup. Positional
 * windows are [10,14) and [14,16) seconds for every trial, including turn. */
static void report(unsigned mode, const State *s, const Score *r)
{
    printf("%d,%s,%u,%08" PRIx32 ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,", OT_NAV_DIM, names[mode], FRAMES,
           r->hash, sqrt(r->position / FRAMES), sqrt(r->velocity / FRAMES),
           sqrt(r->angle / FRAMES) * 57.29577951308232, sqrt(r->peak),
           sqrt(r->gap / (RETURN - LOSS)), sqrt(r->recovery / (SETTLE - RETURN)));
    if (mode == OUTAGE)
        printf("%u", (r->first_fix - RETURN) * 5u);
#if OT_NAV_DIM != 15
    printf(",%.9g,%.9g", sqrt(r->ground / FRAMES), sqrt(s->cov[EKF_TERRAIN][EKF_TERRAIN]));
#else
    printf(",,");
#endif
#if OT_NAV_DIM == 24
    printf(",%.9g,%.9g,%.9g,%.9g", sqrt(r->air[0] / FRAMES), sqrt(r->air[1] / FRAMES),
           sqrt(s->cov[EKF_WIND][EKF_WIND]), sqrt(s->cov[EKF_WIND + 1][EKF_WIND + 1]));
#else
    printf(",,,,");
#endif
    for (unsigned i = 0; i < 3; ++i)
        printf(",%" PRIu32 ",%" PRIu32, s->accepted[i], s->rejected[i]);
#if OT_NAV_DIM != 15
    printf(",%" PRIu32 ",%" PRIu32, s->accepted[EKF_RANGE], s->rejected[EKF_RANGE]);
#else
    printf(",,");
#endif
#if OT_NAV_DIM == 24
    printf(",%" PRIu32 ",%" PRIu32 ",%u", s->accepted[EKF_PITOT], s->rejected[EKF_PITOT],
           r->inhibited);
#else
    printf(",,,");
#endif
    printf(",%d,%.9g\n", FRAMES, r->min_pivot);
}

static bool run(unsigned mode, uint32_t seed)
{
    State s;
    Score r = {.min_pivot = INFINITY, .hash = UINT32_C(2166136261)};
    if (!initialize(&s, &home, 0))
        return false;
    /* All trials start aligned with the same known ground velocity. No
     * subsequent truth samples are supplied to any of the estimators. */
    s.v[0] = SPEED;
    for (unsigned k = 1; k <= FRAMES; ++k) {
        Truth x = trajectory((double)k / HZ, mode != STRAIGHT);
        InstrumentFrame z = instruments(mode, k, &x, &seed);
        r.hash = fingerprint(r.hash, &z);
        if (!advance(&s, &z) || s.now != k * 5000u || !score(&r, &s, &x, k)) {
            fprintf(stderr, "%s: invalid posterior at frame %u\n", names[mode], k);
            return false;
        }
        if (!decisions(&s, mode, k)) {
            fprintf(stderr, "%s: unexpected group decisions at frame %u\n", names[mode], k);
            return false;
        }
#if OT_NAV_DIM == 24
        if (z.have_pitot && s.reason[EKF_PITOT] == EKF_INHIBITED)
            ++r.inhibited;
#endif
    }
    /* Verify sample accounting and fault isolation without ranking filters. */
    unsigned spike = mode == SPIKES ? 1u : 0u;
    unsigned fixes = FRAMES / 20u - (mode == OUTAGE ? (RETURN - LOSS) / 20u : 0u);
    if (s.accepted[0] + spike != FRAMES / 4 || s.accepted[1] + spike != FRAMES / 5 ||
        s.accepted[2] + spike != fixes || s.rejected[0] != spike || s.rejected[1] != spike ||
        s.rejected[2] != spike || !r.first_fix)
        return false;
#if OT_NAV_DIM != 15
    if (s.accepted[EKF_RANGE] + spike != (mode == NO_RANGE ? 0u : FRAMES / 10u) ||
        s.rejected[EKF_RANGE] != spike)
        return false;
#endif
#if OT_NAV_DIM == 24
    if (s.accepted[EKF_PITOT] + s.rejected[EKF_PITOT] != FRAMES / 4 ||
        s.rejected[EKF_PITOT] != r.inhibited + spike || (mode == OUTAGE && r.inhibited <= 4u))
        return false;
#endif
    report(mode, &s, &r);
    return true;
}

/* Keep the same initial seed for every scenario. The all-zero xorshift32
 * state would silently remove the random component from every instrument. */
static bool parse_seed(const char *text, uint32_t *seed)
{
    uint32_t value = 0;
    for (; *text; ++text) {
        if (*text < '0' || *text > '9')
            return false;
        uint32_t digit = (uint32_t)(*text - '0');
        if (value > (UINT32_MAX - digit) / 10u)
            return false;
        value = 10u * value + digit;
    }
    if (!value)
        return false;
    *seed = value;
    return true;
}

int main(int argc, char **argv)
{
    uint32_t seed = UINT32_C(0x616d21);
    if (argc != 1 && (argc != 3 || strcmp(argv[1], "--seed") || !parse_seed(argv[2], &seed))) {
        fputs("Usage: triplex_nav [--seed 1..4294967295]\n", stderr);
        return 2;
    }
    puts("states,scenario,frames,input_id,position_rmse_m,velocity_rmse_mps,attitude_rmse_deg,"
         "peak_position_m,position_10_14s_rmse_m,position_14_16s_rmse_m,gnss_resume_ms,"
         "terrain_rmse_m,terrain_final_sigma_m,wind_n_rmse_mps,wind_e_rmse_mps,"
         "wind_n_final_sigma_mps,wind_e_final_sigma_mps,baro_accepted,baro_rejected,"
         "mag_accepted,mag_rejected,gnss_accepted,gnss_rejected,range_accepted,range_rejected,"
         "pitot_accepted,pitot_rejected,pitot_inhibited,covariance_checks,min_ldlt_pivot");
    for (unsigned i = 0; i < CASES; ++i) {
        if (!run(i, seed)) {
            fprintf(stderr, "%d-state navigation benchmark failed in %s\n", OT_NAV_DIM, names[i]);
            return EXIT_FAILURE;
        }
    }
    return fflush(stdout) || ferror(stdout) ? EXIT_FAILURE : EXIT_SUCCESS;
}
