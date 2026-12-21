/* SPDX-License-Identifier: GPL-3.0-or-later
 * Box-constrained damped least squares for six thrusts and four surfaces.
 * Use QR on the augmented free problem. A bound is released only
 * when its projected gradient has the incorrect sign. */
#include "tilt_internal.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "ResponseAllocation.hpp"
#endif

enum { N = F11_EFFECTORS, LIMIT = 64 };
static const double error_scale[4] = {12., 10., 10., 2.};

/* Givens rotations preserve the residual norm without forming B'B. */
template<unsigned Rows>
static bool solve_free(double b[Rows][N], const double d[Rows], const int fixed[N], const double u[N],
                       double x[N])
{
    double a[Rows + N][N + 1] = {{}};
    unsigned select[N], n = 0;
    for (unsigned i = 0; i < Rows; i++) {
        a[i][N] = d[i];
        for (unsigned j = 0; j < N; j++)
            if (fixed[j])
                a[i][N] -= b[i][j] * u[j];
    }
    for (unsigned j = 0; j < N; j++) {
        x[j] = u[j];
        if (fixed[j])
            continue;
        select[n] = j;
        for (unsigned i = 0; i < Rows; i++)
            a[i][n] = b[i][j];
        a[Rows + n][n] = 1.;
        n++;
    }
    for (unsigned i = 0; i < n; i++) {
        for (unsigned r = i + 1; r < Rows + n; r++) {
            if (a[r][i] == 0.)
                continue;
            double h = rm11_rotation_norm(a[i][i], a[r][i]);
            if (!(h > 0.) || !isfinite(h))
                return false;
            double c = a[i][i] / h, s = a[r][i] / h;
            a[i][i] = h;
            for (unsigned j = i + 1; j <= N; j++) {
                double y = a[i][j];
                a[i][j] = c * y + s * a[r][j];
                a[r][j] = c * a[r][j] - s * y;
            }
        }
    }
    for (unsigned i = n; i-- > 0;) {
        double y = a[i][N];
        for (unsigned j = i + 1; j < n; j++)
            y -= a[i][j] * x[select[j]];
        if (!(fabs(a[i][i]) > 1.e-9))
            return false;
        x[select[i]] = y / a[i][i];
        if (!isfinite(x[select[i]]))
            return false;
    }
    return true;
}
template<unsigned Rows, class Problem>
static bool solve_box(const Problem *p, double solution[N], double residual[Rows],
                      unsigned *iterations, double surface_scale, const double (&weights)[Rows],
                      double thrust_scale = 1800.)
{
    if (!p || !solution || !residual || !iterations)
        return false;
    double b[Rows][N], d[Rows], scale[N], u[N] = {}, lo[N], hi[N];
    int fixed[N] = {};
    for (unsigned j = 0; j < N; j++) {
        scale[j] = j < 6 ? thrust_scale : surface_scale;
        double min = j < 6 ? 0. : -.6, max = j < 6 ? 7000. : .6;
        if (!valid(p->lo[j], min, max) || !valid(p->hi[j], p->lo[j], max) ||
            !valid(p->preference[j], min, max))
            return false;
        lo[j] = (p->lo[j] - p->preference[j]) / scale[j];
        hi[j] = (p->hi[j] - p->preference[j]) / scale[j];
        u[j] = bound(0., lo[j], hi[j]);
        if (lo[j] == hi[j])
            fixed[j] = 2;
    }
    for (unsigned i = 0; i < Rows; i++) {
        if (!valid(p->target[i], -1.e6, 1.e6))
            return false;
        d[i] = p->target[i];
        for (unsigned j = 0; j < N; j++) {
            if (!valid(p->b[i][j], -3.e5, 3.e5))
                return false;
            d[i] -= p->b[i][j] * p->preference[j];
            b[i][j] = p->b[i][j] * scale[j] / weights[i];
        }
        d[i] /= weights[i];
    }
    for (unsigned k = 1; k <= LIMIT; k++) {
        double x[N], step = 1.;
        if (!solve_free<Rows>(b, d, fixed, u, x))
            return false;
        unsigned blocker = N;
        for (unsigned j = 0; j < N; j++) {
            if (fixed[j] || x[j] == u[j])
                continue;
            double a = 1.;
            if (x[j] < lo[j])
                a = (lo[j] - u[j]) / (x[j] - u[j]);
            if (x[j] > hi[j])
                a = (hi[j] - u[j]) / (x[j] - u[j]);
            if (a < step) {
                step = a;
                blocker = j;
            }
        }
        for (unsigned j = 0; j < N; j++)
            if (!fixed[j])
                u[j] = bound(u[j] + step * (x[j] - u[j]), lo[j], hi[j]);
        if (blocker < N) {
            bool lower = x[blocker] < lo[blocker];
            fixed[blocker] = lower ? -1 : 1;
            u[blocker] = lower ? lo[blocker] : hi[blocker];
            continue;
        }
        double mismatch[Rows];
        for (unsigned i = 0; i < Rows; i++) {
            mismatch[i] = d[i];
            for (unsigned j = 0; j < N; j++)
                mismatch[i] -= b[i][j] * u[j];
        }
        double worst = 1.e-8;
        unsigned release = N;
        for (unsigned j = 0; j < N; j++)
            if (fixed[j] == 1 || fixed[j] == -1) {
                double gradient = u[j];
                for (unsigned i = 0; i < Rows; i++)
                    gradient -= b[i][j] * mismatch[i];
                double wrong = (double)fixed[j] * gradient;
                if (wrong > worst) {
                    release = j;
                    worst = wrong;
                }
            }
        if (release < N) {
            fixed[release] = 0;
            continue;
        }
        double result[N], r[Rows];
        for (unsigned j = 0; j < N; j++) {
            result[j] = bound(p->preference[j] + scale[j] * u[j], p->lo[j], p->hi[j]);
            if (!isfinite(result[j]))
                return false;
        }
        for (unsigned i = 0; i < Rows; i++) {
            r[i] = p->target[i];
            for (unsigned j = 0; j < N; j++)
                r[i] -= p->b[i][j] * result[j];
            if (!isfinite(r[i]))
                return false;
        }
        /* Recheck primal residuals and gradient on the actual bounded output.
         * This test is independent of the normalized coordinates of the free solve. */
        for (unsigned j = 0; j < N; j++)
            if (hi[j] > lo[j]) {
                double g = (result[j] - p->preference[j]) / scale[j];
                for (unsigned i = 0; i < Rows; i++)
                    g -= b[i][j] * r[i] / weights[i];
                if (!isfinite(g) || (result[j] > p->lo[j] + 1.e-8 && g > 1.e-4) ||
                    (result[j] < p->hi[j] - 1.e-8 && g < -1.e-4))
                    return false;
            }
        for (unsigned j = 0; j < N; j++)
            solution[j] = result[j];
        for (unsigned i = 0; i < Rows; i++)
            residual[i] = r[i];
        *iterations = k;
        return true;
    }
    return false;
}

bool f11_allocate(const F11Problem *p, double solution[N], double residual[4], unsigned *iterations)
{
    return solve_box(p, solution, residual, iterations, .32, error_scale);
}

#if defined(OT_RATE_PID) && OT_RATE_PID
bool opentriplex::allocate_response(const ResponseProblem& problem, double *solution,
                                    double *residual, unsigned& iterations) noexcept
{
    constexpr double scales[] = {12., 12., 10., 10., 2.};
    return valid(problem.thrust_scale_n, 20., 1800.) &&
           solve_box(&problem, solution, residual, &iterations, .32, scales, problem.thrust_scale_n);
}

bool f11_allocate_scheduled(const F11Problem *p, double priority, double *solution,
                            double *residual, unsigned *iterations)
{
    // Scaling a column changes only the travel cost in the augmented
    // solve. Bounds, requested wrench and physical residuals stay in SI.
    return valid(priority, 0., 1.) &&
           solve_box(p, solution, residual, iterations, .32 * (1. + priority), error_scale);
}
#endif
