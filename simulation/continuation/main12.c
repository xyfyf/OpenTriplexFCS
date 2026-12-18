/* SPDX-License-Identifier: GPL-3.0-or-later
 * Offline comparison of explicit, common-command assumptions after refusal. */
#include "cases12.h"
#include "motion12.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *const cases[] = {"loss0", "gap", "blackout"};
static const struct {
    const char *name;
    unsigned hold_steps;
} policies[] = {{"hold", M11_FRAMES}, {"zero", 0}, {"delay", 20}};
static B12Run bench;

typedef struct {
    const char *scenario, *policy;
    double plane;
    unsigned horizon, substeps;
} Options;

static bool number(const char *arg, unsigned max, unsigned *out)
{
    unsigned n = 0;
    for (; *arg; ++arg) {
        if (*arg < '0' || *arg > '9') return false;
        n = 10u * n + (unsigned)(*arg - '0');
        if (n > max) return false;
    }
    *out = n;
    return n != 0;
}

static bool parse(Options *o, int argc, char **argv)
{
    *o = (Options){.plane = C12_GROUND_DOWN_M, .horizon = C12_DEFAULT_STEPS, .substeps = 2};
    for (int i = 1; i < argc; ++i) {
        const char *arg = argv[i];
        if (++i >= argc) return false;
        if (!strcmp(arg, "--trace") && !o->scenario && i + 1 < argc) {
            o->scenario = argv[i];
            o->policy = argv[++i];
        } else if (!strcmp(arg, "--steps")) {
            if (!number(argv[i], M11_FRAMES, &o->horizon)) return false;
        } else if (!strcmp(arg, "--substeps")) {
            if (!number(argv[i], 16u, &o->substeps)) return false;
        } else if (!strcmp(arg, "--ground-down-m")) {
            char *end;
            o->plane = strtod(argv[i], &end);
            if (end == argv[i] || *end || !isfinite(o->plane)) return false;
        } else return false;
    }
    return true;
}

static bool replay(const S12Case *scenario, M11Input *input)
{
    F11World world;
    f11_defaults(&world);
    if (!b12_init(&bench, &world, 91)) return false;
    for (unsigned k = 0; k < M11_FRAMES; ++k) {
        B12Faults faults;
        if (!s12_stimulus(scenario, k, input, &faults)) return false;
        unsigned result = b12_step(&bench, input, &faults);
        if (result == B12_OK) continue;
        return result != B12_INVALID && bench.terminal && !bench.report.committed &&
               k && bench.fabric.commits == k && bench.flight.next == k;
    }
    return false;
}

static void header(bool trace)
{
    printf("case,policy,exit_frame,commits,stage,flight,no_pair,start_clearance_m,"
           "ground_down_m,substeps,horizon_steps,step,time_s,status,limit_mask,"
           "first_limit_mask,first_limit_step,first_limit_s,ground_crossed,ground_time_s,"
           "ground_down_mps,ground_horizontal_mps,numeric_attempt_step,"
           "north_m,east_m,down_m,vn_mps,ve_mps,vd_mps,roll_rad,pitch_rad,yaw_rad,"
           "p_radps,q_radps,r_radps,alpha_rad,pressure_pa");
    if (trace) {
        printf(",input_frame,failed,jammed,stuck_surface,supply_fault");
        const char *const names[] = {"cmd", "actual"};
        for (unsigned k = 0; k < 2; ++k) {
            for (unsigned j = 0; j < 6; ++j) printf(",%s_thrust%u_N", names[k], j);
            for (unsigned j = 0; j < 6; ++j) printf(",%s_tilt%u_rad", names[k], j);
            for (unsigned j = 0; j < 4; ++j) printf(",%s_surface%u_rad", names[k], j);
        }
    }
    putchar('\n');
}

static void actuators(const F11Actuators *a)
{
    for (unsigned j = 0; j < 6; ++j) printf(",%.17g", a->thrust[j]);
    for (unsigned j = 0; j < 6; ++j) printf(",%.17g", a->tilt[j]);
    for (unsigned j = 0; j < 4; ++j) printf(",%.17g", a->surface[j]);
}

static void row(const S12Case *scenario, const Options *o, unsigned policy, const C12Run *r,
                const M11Input *input, const F11Actuators *cmd)
{
    const B12Report *b = &bench.report;
    printf("%s,%s,%u,%" PRIu32 ",%s,%s,%u,%.17g,%.17g,%u,%u,%u,%.9g,%s,%u,%u,",
           scenario->name, policies[policy].name, b->frame, bench.fabric.commits,
           b12_reason(b->cause), m11_code(b->control), b->no_pair,
           r->ground_down_m - bench.flight.plant.body.p[2], r->ground_down_m,
           o->substeps, r->horizon_steps, r->steps, r->steps * F11_DT,
           c12_status(r->status), r->limit_mask, r->first_limit_mask);
    if (r->first_limit_mask) printf("%u,%.9g", r->first_limit_step, r->first_limit_step * F11_DT);
    else putchar(',');
    if (r->ground_crossed) {
        printf(",1,%.17g,%.17g,%.17g,", r->ground_time_s,
               r->ground_down_mps, r->ground_horizontal_mps);
    } else printf(",0,,,,");
    if (r->status == C12_NUMERIC) printf("%u", r->steps + 1u);
    const O10Truth *x = &r->plant.body;
    for (unsigned j = 0; j < 3; ++j) printf(",%.17g", x->p[j]);
    for (unsigned j = 0; j < 3; ++j) printf(",%.17g", x->v[j]);
    printf(",%.17g,%.17g,%.17g", r->roll, r->pitch, r->yaw);
    for (unsigned j = 0; j < 3; ++j) printf(",%.17g", x->omega[j]);
    printf(",%.17g,%.17g", r->alpha, r->pressure);
    if (o->scenario) {
        if (cmd) {
            const F11World *w = &input->world;
            printf(",%u,%u,%u,%u,%u", input->frame, w->failed, w->jammed,
                   w->stuck_surface, w->supply_fault);
            actuators(cmd);
        } else {
            /* No continuation input has been applied at sample zero. */
            for (unsigned j = 0; j < 5 + 6 + 6 + 4; ++j) putchar(',');
        }
        actuators(&r->plant.actual);
    }
    putchar('\n');
}

static bool simulate(const S12Case *scenario, const Options *o, unsigned policy,
                     const M11Input *exit_input)
{
    C12Run r;
    if (o->horizon > M11_FRAMES - exit_input->frame ||
        !c12_init(&r, &bench.flight.plant, &exit_input->world, o->plane, o->horizon)) return false;
    if (o->scenario) row(scenario, o, policy, &r, NULL, NULL);
    F11Actuators cmd = bench.flight.last_command;
    while (r.status == C12_RUNNING) {
        /* The first interval is exactly the one that B12 did not commit.
         * Continue physical faults. There are no new transactions or votes. */
        M11Input input;
        B12Faults unused;
        if (!s12_stimulus(scenario, exit_input->frame + r.steps, &input, &unused)) return false;
        if (r.steps >= policies[policy].hold_steps) {
            for (unsigned j = 0; j < 6; ++j) cmd.thrust[j] = 0.;
        }
        c12_step(&r, &input.world, &cmd, o->substeps);
        if (o->scenario) row(scenario, o, policy, &r, &input, &cmd);
    }
    if (!o->scenario) row(scenario, o, policy, &r, NULL, NULL);
    return r.status != C12_INVALID;
}

static int usage(void)
{
    fputs("triplex_motion [--trace loss0|gap|blackout hold|zero|delay] "
          "[--steps N] [--substeps 1..16] [--ground-down-m D]\n", stderr);
    return 2;
}

int main(int argc, char **argv)
{
    Options o;
    if (!parse(&o, argc, argv)) return usage();
    bool started = false;
    for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
        if (o.scenario && strcmp(o.scenario, cases[i])) continue;
        S12Case scenario;
        M11Input input;
        if (!s12_lookup(cases[i], &scenario) || !replay(&scenario, &input)) {
            fprintf(stderr, "No usable refusal for %s\n", cases[i]);
            return 3;
        }
        for (unsigned j = 0; j < sizeof policies / sizeof *policies; ++j) {
            if (o.policy && strcmp(o.policy, policies[j].name)) continue;
            if (!started) header(o.scenario != NULL);
            started = true;
            if (!simulate(&scenario, &o, j, &input)) {
                fprintf(stderr, "Invalid continuation or horizon for %s\n", cases[i]);
                return 3;
            }
        }
    }
    if (!started) return usage();
    return fflush(stdout) || ferror(stdout) ? 4 : 0;
}
