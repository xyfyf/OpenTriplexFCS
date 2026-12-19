/* SPDX-License-Identifier: GPL-3.0-or-later
 * Deterministic end-to-end hover disturbances. No direct controller access
 * to the imposed moment or to the measurement of truth used for scoring. */
#include "triplex10.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

constexpr unsigned START = 400, END = 2400, STOP = 4400, WINDOW = 400;
static T10Run plant;
static const double dt = .005, deg = 57.29577951308232;
static const double arm[3][6] = {{4., 1.7, 1.1, -4., -1.7, -1.1},
                                 {.7, .7, -1.4, .7, .7, -1.4},
                                 {.08, -.08, .08, -.08, .08, -.08}};
#if defined(OT_RATE_PID) && OT_RATE_PID
#define CTRL "PID"
#else
#define CTRL "P"
#endif

typedef struct {
    const char *label;
    unsigned axis;
    double moment;
    unsigned release;
} Case;
static const Case cases[] = {{"roll_pos", 0, 480., END},
                             {"roll_neg", 0, -480., END},
                             {"pitch_pos", 1, 620., END},
                             {"pitch_neg", 1, -620., END},
                             {"yaw_pos", 2, 174., END},
                             {"yaw_neg", 2, -174., END},
                             {"yaw_limit_pos", 2, 1500., START + 240},
                             {"yaw_limit_neg", 2, -1500., START + 240}};
static double sq(double x)
{
    return x * x;
}
static double norm(const double x[3])
{
    return sqrt(sq(x[0]) + sq(x[1]) + sq(x[2]));
}
static double angle(const double q[4], unsigned j)
{
    if (j == 0)
        return atan2(2. * (q[0] * q[1] + q[2] * q[3]), 1. - 2. * (sq(q[1]) + sq(q[2])));
    if (j == 1)
        return asin(2. * (q[0] * q[2] - q[3] * q[1]));
    return atan2(2. * (q[0] * q[3] + q[1] * q[2]), 1. - 2. * (sq(q[2]) + sq(q[3])));
}
static double torque(const double t[6], unsigned j)
{
    double m = 0.;
    for (unsigned k = 0; k < 6; k++)
        m += arm[j][k] * t[k];
    return m;
}
static int run(const Case *c, bool trace)
{
    const unsigned axis = c->axis;
    double steady = 0., final = 0., max_rate = 0., max_angle = 0., max_delta = 0.,
           max_thrust_step = 0.;
    double max_pos = 0., dist = 0., rest = 0., peak_lag = 0., max_error = 0., max_i = 0.;
    unsigned lost = 0, limited = 0, blocked = 0, switched = 0;
    if (!t10_init(&plant))
        return 1;
    for (unsigned k = 0; k < STOP; ++k) {
        T10Input in = {.frame = k};
        if (k >= START && k < c->release)
            in.disturbance[axis] = c->moment;
        T10Record prev = plant.last;
        unsigned status = t10_step(&plant, &in);
        T10Record *r = &plant.last;
        if (status != T10_OK || r->selected >= 3 || r->endpoint_mask != 63u) {
            fprintf(stderr, "%s stopped at %u, code %u, votes %u\n", c->label, k, status,
                    r->authority);
            return 1;
        }
        if (r->authority != 7u)
            lost++;
        const double *q = plant.plant.body.q;
        double w = plant.plant.body.omega[axis], a = deg * angle(q, axis);
        double demand = r->request[axis + 1], allocated = torque(r->delivered, axis);
        double model = torque(plant.plant.thrust, axis), pos = norm(plant.plant.body.p);
        if (!isfinite(w + a + demand + allocated + model + pos))
            return 1;
        max_pos = fmax(pos, max_pos);
        peak_lag = fmax(peak_lag, fabs(allocated - model));
        max_error = fmax(max_error, fabs(demand - allocated));
        max_rate = fmax(max_rate, fabs(w));
        max_angle = fmax(max_angle, fabs(a));
        if (k >= START && k < c->release)
            dist += dt * fabs(a);
        if (k >= c->release)
            rest += dt * fabs(a);
        if (k >= END - WINDOW && k < END)
            steady += sq(a);
        if (k >= STOP - WINDOW)
            final += sq(a);
        if (k) {
            if (prev.selected != r->selected)
                switched++;
            max_delta = fmax(max_delta, fabs(demand - prev.request[axis + 1]));
            for (unsigned j = 0; j < 6; ++j)
                max_thrust_step = fmax(max_thrust_step, fabs(r->delivered[j] - prev.delivered[j]));
        }
        if (fabs(demand) == (axis == 2 ? 720. : 10000.))
            limited++;
#if defined(OT_RATE_PID) && OT_RATE_PID
        const OtRate *s = &plant.laws[r->selected].rate;
        if (s->blocked & (1u << axis))
            blocked++;
        max_i = fmax(max_i, fabs(s->integral[axis]));
#endif
        if (trace) {
            printf("%u,%.3f,%.7g,%.10g,%.10g,%.9g,%.9g,%.9g,%.9g,%u,%u,", k, (k + 1) * dt,
                   in.disturbance[axis], a, w, pos, demand, allocated, model, r->selected,
                   r->authority);
#if defined(OT_RATE_PID) && OT_RATE_PID
            printf("%.9g,%.9g,%.9g,%.9g,%.9g,%u", s->p[axis], s->prior_i[axis], s->d[axis],
                   s->ff[axis], s->shortfall[axis], (s->blocked >> axis) & 1u);
#else
            printf(",,,,,");
#endif
            putchar('\n');
        }
    }
    if (!trace) {
        printf(
            "%d,%s,%s,%u,%u,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%u,%u,%u,%u,%.8g,%.8g\n",
            OT_NAV_DIM, CTRL, c->label, STOP, c->release - START, max_angle, max_rate, max_pos,
            dist, rest, sqrt(steady / WINDOW), sqrt(final / WINDOW), max_delta, max_thrust_step,
            max_error, peak_lag, switched, lost, limited, blocked, max_i, c->moment);
    }
    /* Check rejection, limiting and recovery separately from score reporting.
     * The legacy hover selector had no common published-wrench slew origin. */
    if (lost || !switched || max_thrust_step > 1200.00000001 || max_angle > 20. || max_pos > 1. ||
        sqrt(final / WINDOW) > .10 || (c->release < END && !limited))
        return 1;
#if T10_TRACK_PUBLICATION
    if (max_delta > (axis == 2 ? 40. : 650.) + 1.e-8)
        return 1;
#endif
#if defined(OT_RATE_PID) && OT_RATE_PID
    if (c->release < END && !blocked)
        return 1;
#endif
    return 0;
}

int main(int argc, char **argv)
{
    bool trace = argc == 3 && !strcmp(argv[1], "--trace");
    bool sweep = argc == 2 && !strcmp(argv[1], "--sweep");
    if (argc != 1 && !trace && !sweep)
        return 2;
    if (trace) {
        bool found = false;
        for (unsigned j = 0; j < sizeof cases / sizeof *cases; ++j)
            if (!strcmp(argv[2], cases[j].label))
                found = true;
        if (!found)
            return 2;
    }
    const double scales[] = {1., .75, .875, 1.125, 1.25};
    if (trace)
        puts("frame,time_s,disturbance_nm,angle_deg,rate_rad_s,position_m,demand_nm,allocated_nm,"
             "plant_nm,lane,votes,p_rad_s2,i_rad_s2,d_rad_s2,ff_rad_s2,shortfall_rad_s2,i_blocked");
    else
        puts(
            "states,controller,scenario,frames,disturbed_frames,peak_deg,peak_rad_s,peak_position_m,"
            "loaded_iae_deg_s,recovery_iae_deg_s,rms_10_12_deg,rms_20_22_deg,max_moment_step_nm,"
            "max_station_step_n,allocation_deficit_nm,model_lag_nm,switches,partial_votes,clipped,"
            "i_blocked,peak_i_rad_s2,moment_nm");
    int result = 0;
    for (unsigned i = 0; i < (sweep ? sizeof scales / sizeof *scales : 1u); ++i) {
        for (unsigned j = 0; j < sizeof cases / sizeof *cases; ++j) {
            Case test = cases[j];
            if (trace && strcmp(argv[2], test.label))
                continue;
            test.moment *= scales[i];
            int status = run(&test, trace);
            if (status)
                fprintf(stderr, "Control check failed: %s %.3g N m\n", test.label, test.moment);
            if (trace)
                return status || fflush(stdout) || ferror(stdout);
            result |= status;
        }
    }
    return trace ? 2 : result || fflush(stdout) || ferror(stdout);
}
