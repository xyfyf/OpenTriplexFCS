// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed-storage, right-multiplicative error-state filter for the local SIL model.
// Attitude maps body FRD into NED. No heap, shared mutable state or sensor I/O.
#include "eskf.h"

namespace
{
constexpr unsigned N = OT_NAV_DIM;
constexpr double gravity = 9.80665;
static_assert(EKF_EARTH == BG_ERR + 3 && EKF_TERRAIN + 1 == 22);
static_assert(sizeof(double) == 8 && __DBL_MANT_DIG__ == 53);

template <unsigned Rows, unsigned Cols> struct Matrix {
    double data[Rows][Cols]{};
    double *operator[](unsigned i) { return data[i]; }
    const double *operator[](unsigned i) const { return data[i]; }
};

using Rotation = Matrix<3, 3>;
bool inside(double x, double lo, double hi)
{
    return x >= lo && x <= hi;
}
double square(double x)
{
    return x * x;
}
double norm3(const double a[3])
{
    return square(a[0]) + square(a[1]) + square(a[2]);
}

Rotation skew(const double a[3])
{
    return {{{0., -a[2], a[1]}, {a[2], 0., -a[0]}, {-a[1], a[0], 0.}}};
}

Rotation dcm(const double q[4])
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    return {{{1. - 2. * (y * y + z * z), 2. * (x * y - w * z), 2. * (x * z + w * y)},
             {2. * (x * y + w * z), 1. - 2. * (x * x + z * z), 2. * (y * z - w * x)},
             {2. * (x * z - w * y), 2. * (y * z + w * x), 1. - 2. * (x * x + y * y)}}};
}

void compose(double q[4], double t, double a, double b, double c)
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    q[0] = w * t - x * a - y * b - z * c;
    q[1] = x * t + w * a + y * c - z * b;
    q[2] = y * t + w * b + z * a - x * c;
    q[3] = z * t + w * c + x * b - y * a;
    const double inv = 1. / __builtin_sqrt(square(q[0]) + norm3(q + 1));
    for (unsigned i = 0; i < 4; ++i)
        q[i] *= inv;
}

// Exp(d) and its right Jacobian. Prediction is bounded to |d| < 0.143 rad
// by IMU, bias and time checks. Series avoid cancellation near zero.
struct Spin {
    Rotation r, jr;
    Spin(double q[4], const double d[3])
    {
        const double a = norm3(d), u = .25 * a;
        const double w = 1. + u * (-.5 + u * (1. / 24. + u * (-1. / 720. + u / 40320.)));
        const double s =
            .5 * (1. + u * (-1. / 6. + u * (1. / 120. + u * (-1. / 5040. + u / 362880.))));
        const double dq[4] = {w, s * d[0], s * d[1], s * d[2]};
        compose(q, w, dq[1], dq[2], dq[3]);
        r = dcm(dq);
        const double b = 2. * s * s;
        const double c =
            1. / 6. + a * (-1. / 120. + a * (1. / 5040. + a * (-1. / 362880. + a / 39916800.)));
        const Rotation cross = skew(d);
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned j = 0; j < 3; ++j) {
                const double eye = i == j ? 1. : 0.;
                jr[i][j] = eye - b * cross[i][j] + c * (d[i] * d[j] - eye * a);
            }
    }
};

// A failed pivot or a non-finite entry is an error. No silent diagonal repair.
template <unsigned Size> bool factor(const double (&a)[Size][Size], Matrix<Size, Size>& l)
{
    for (unsigned i = 0; i < Size; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            double p = a[i][j];
            if (p != a[j][i] || !inside(p, -1.e12, 1.e12))
                return false;
            for (unsigned k = 0; k < j; ++k)
                p -= l[i][k] * l[j][k];
            if (i == j) {
                if (!inside(p, 1.e-15, 1.e12))
                    return false;
                l[i][j] = __builtin_sqrt(p);
            } else
                l[i][j] = p / l[j][j];
        }
    }
    return true;
}

bool healthy(const EkfState& s)
{
    if (!inside(square(s.q[0]) + norm3(s.q + 1), .99999, 1.00001) ||
        !inside(s.terrain, -5200., 5200.) || !inside(norm3(s.earth), 25., 14400.))
        return false;
    for (unsigned i = 0; i < 3; ++i) {
        if (!inside(s.p[i], -5000., 5000.) || !inside(s.v[i], -120., 120.) ||
            !inside(s.ba[i], -2., 2.) || !inside(s.bg[i], -.2, .2) || !inside(s.body[i], -60., 60.))
            return false;
    }
#if OT_NAV_DIM == 24
    for (double w : s.wind)
        if (!inside(w, -65., 65.))
            return false;
#endif
    Matrix<N, N> l;
    return factor(s.cov, l);
}

// F equals identity except for Rows consecutive rows. Form just those rows
// of F*P, finishing all reads before overwriting the symmetric result.
template <unsigned First, unsigned Rows> void transport(EkfState& s, const Matrix<Rows, N>& f)
{
    static_assert(First + Rows <= N);
    Matrix<Rows, N> t;
    for (unsigned i = 0; i < Rows; ++i)
        for (unsigned k = 0; k < N; ++k)
            if (f[i][k] != 0.)
                for (unsigned j = 0; j < N; ++j)
                    t[i][j] += f[i][k] * s.cov[k][j];
    for (unsigned i = 0; i < Rows; ++i) {
        for (unsigned j = 0; j < N; ++j) {
            double p = t[i][j];
            if (j >= First && j < First + Rows) {
                if (j > First + i)
                    continue;
                p = 0.;
                for (unsigned k = 0; k < N; ++k)
                    p += t[i][k] * f[j - First][k];
            }
            s.cov[First + i][j] = s.cov[j][First + i] = p;
        }
    }
}

bool predict(EkfState& s, const ImuData& m)
{
    const uint32_t us = m.us - s.now;
    if (us < 1000u || us > 10000u)
        return false;
    const double dt = us * 1.e-6;
    double a[3], delta[3], half[3], qmid[4] = {s.q[0], s.q[1], s.q[2], s.q[3]};
    for (unsigned i = 0; i < 3; ++i) {
        if (!inside(m.a[i], -40., 40.) || !inside(m.w[i], -8., 8.))
            return false;
        a[i] = m.a[i] - s.ba[i];
        delta[i] = (m.w[i] - s.bg[i]) * dt;
        half[i] = delta[i] * .5;
    }
    const Spin mid(qmid, half), full(s.q, delta);
    const Rotation r = dcm(qmid), sa = skew(a);
    Rotation sensitivity;
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = 0; j < 3; ++j)
            for (unsigned k = 0; k < 3; ++k)
                sensitivity[i][j] -= r[i][k] * sa[k][j] * dt;
    Matrix<9, N> f;
    for (unsigned i = 0; i < 9; ++i)
        f[i][i] = 1.;
    for (unsigned i = 0; i < 3; ++i) {
        double acc = i == 2 ? gravity : 0.;
        f[i][VEL_ERR + i] = dt;
        for (unsigned j = 0; j < 3; ++j) {
            acc += r[i][j] * a[j];
            double dv = 0., dbg = 0.;
            for (unsigned k = 0; k < 3; ++k) {
                dv += sensitivity[i][k] * mid.r[j][k];
                dbg -= sensitivity[i][k] * mid.jr[k][j] * .5 * dt;
            }
            f[VEL_ERR + i][ROT_ERR + j] = dv;
            f[VEL_ERR + i][BG_ERR + j] = dbg;
            f[VEL_ERR + i][BA_ERR + j] = -r[i][j] * dt;
            f[i][ROT_ERR + j] = .5 * dt * dv;
            f[i][BG_ERR + j] = .5 * dt * dbg;
            f[i][BA_ERR + j] = -.5 * dt * dt * r[i][j];
            f[ROT_ERR + i][ROT_ERR + j] = full.r[j][i];
            f[ROT_ERR + i][BG_ERR + j] = -dt * full.jr[i][j];
        }
        s.p[i] += dt * (s.v[i] + .5 * dt * acc);
        s.v[i] += dt * acc;
    }
    transport<0>(s, f);
    // Continuous white acceleration and local random walks in SI and uT.
    for (unsigned i = 0; i < 3; ++i) {
        constexpr double qa = .0025;
        s.cov[i][i] += qa * dt * dt * dt / 3.;
        s.cov[i][i + 3] += qa * dt * dt * .5;
        s.cov[i + 3][i] = s.cov[i][i + 3];
        s.cov[i + 3][i + 3] += qa * dt;
        s.cov[ROT_ERR + i][ROT_ERR + i] += 4.e-6 * dt;
        s.cov[BA_ERR + i][BA_ERR + i] += 1.e-6 * dt;
        s.cov[BG_ERR + i][BG_ERR + i] += 1.e-8 * dt;
        s.cov[EKF_EARTH + i][EKF_EARTH + i] += 1.e-6 * dt;
        s.cov[EKF_BODY + i][EKF_BODY + i] += 1.e-5 * dt;
    }
    s.cov[EKF_TERRAIN][EKF_TERRAIN] += .0025 * dt;
    for (unsigned i = EKF_WIND; i < N; ++i)
        s.cov[i][i] += .04 * dt;
    s.now = m.us;
    s.gnss_age_us = s.gnss_age_us > UINT32_MAX - us ? UINT32_MAX : s.gnss_age_us + us;
    return true;
}

void inject(EkfState& s, const double dx[N])
{
    for (unsigned i = 0; i < 3; ++i) {
        s.p[i] += dx[POS_ERR + i];
        s.v[i] += dx[VEL_ERR + i];
        s.ba[i] += dx[BA_ERR + i];
        s.bg[i] += dx[BG_ERR + i];
        s.earth[i] += dx[EKF_EARTH + i];
        s.body[i] += dx[EKF_BODY + i];
    }
    s.terrain += dx[EKF_TERRAIN];
#if OT_NAV_DIM == 24
    for (unsigned i = 0; i < 2; ++i)
        s.wind[i] += dx[EKF_WIND + i];
#endif
    const double *d = dx + ROT_ERR;
    if (norm3(d) == 0.)
        return;
    compose(s.q, 1., .5 * d[0], .5 * d[1], .5 * d[2]);
    // Exact local reset derivative for the normalized [1, d/2] retraction.
    const Rotation cross = skew(d);
    Matrix<3, N> reset;
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = 0; j < 3; ++j)
            reset[i][ROT_ERR + j] = ((i == j ? 1. : 0.) - .5 * cross[i][j]) / (1. + .25 * norm3(d));
    transport<ROT_ERR>(s, reset);
}

template <unsigned Rows> struct Measurement {
    Matrix<Rows, N> h;
    double residual[Rows]{}, variance[Rows]{};
};

// Whiten the complete innovation before changing any state. For range and
// pressure use Schmidt updates: uncertainty in the primary solution enters
// the innovation, while corrections go only to terrain or horizontal wind.
template <unsigned Group, unsigned Rows> unsigned fuse(EkfState& s, const Measurement<Rows>& z)
{
    Matrix<N, Rows> b;
    Matrix<Rows, Rows> innovation, l;
    for (unsigned i = 0; i < N; ++i)
        for (unsigned j = 0; j < Rows; ++j)
            for (unsigned k = 0; k < N; ++k)
                b[i][j] += s.cov[i][k] * z.h[j][k];
    for (unsigned i = 0; i < Rows; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            double x = i == j ? z.variance[i] : 0.;
            for (unsigned k = 0; k < N; ++k)
                x += z.h[i][k] * b[k][j];
            innovation[i][j] = innovation[j][i] = x;
        }
    }
    if (!factor(innovation.data, l))
        return EKF_NUMERIC;
    double normalized[Rows]{}, nis = 0.;
    for (unsigned i = 0; i < Rows; ++i) {
        double v = z.residual[i];
        for (unsigned j = 0; j < i; ++j)
            v -= l[i][j] * normalized[j];
        normalized[i] = v / l[i][i];
        nis += square(normalized[i]);
    }
    if (!__builtin_isfinite(nis))
        return EKF_NUMERIC;
    s.nis[Group] = nis;
    constexpr double gate = Rows == 1 ? 25. : Rows == 3 ? 32. : 40.;
    if (nis > gate)
        return EKF_OUTLIER;

    // B = P H' inv(L'), S = L L'. D is the applied gain times L.
    // Joseph form P - D B' - B D' + D D' permits zeroed gain rows.
    Matrix<N, Rows> d;
    double dx[N]{};
    for (unsigned i = 0; i < N; ++i) {
        const bool active = Group == EKF_RANGE   ? i == EKF_TERRAIN
                            : Group == EKF_PITOT ? i >= EKF_WIND
                                                 : true;
        for (unsigned j = 0; j < Rows; ++j) {
            for (unsigned k = 0; k < j; ++k)
                b[i][j] -= l[j][k] * b[i][k];
            b[i][j] /= l[j][j];
            if (active)
                d[i][j] = b[i][j];
            dx[i] += d[i][j] * normalized[j];
        }
    }
    if (!inside(norm3(dx + ROT_ERR), 0., .25 * .25))
        return EKF_OUTLIER;
    for (unsigned i = 0; i < N; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            double p = s.cov[i][j];
            for (unsigned k = 0; k < Rows; ++k)
                p += d[i][k] * d[j][k] - d[i][k] * b[j][k] - b[i][k] * d[j][k];
            s.cov[i][j] = s.cov[j][i] = p;
        }
    }
    inject(s, dx);
    return EKF_OK;
}

unsigned barometer(EkfState& s, const Pressure& p)
{
    if (!inside(p.pa, 30000., 110000.))
        return EKF_INVALID;
    Measurement<1> z;
    z.residual[0] = (double(p.pa) - s.ref.p0) * (8434.5 / s.ref.p0) - s.p[2];
    z.variance[0] = .25;
    z.h[0][POS_ERR + 2] = 1.;
    return fuse<EKF_BARO>(s, z);
}

unsigned magnetic(EkfState& s, const Magnetic& m)
{
    const Rotation r = dcm(s.q);
    double local[3]{};
    for (unsigned j = 0; j < 3; ++j)
        for (unsigned k = 0; k < 3; ++k)
            local[j] += r[k][j] * s.earth[k];
    const Rotation cross = skew(local);
    Measurement<3> z;
    for (unsigned j = 0; j < 3; ++j) {
        if (!inside(m.ut[j], -150., 150.))
            return EKF_INVALID;
        z.residual[j] = m.ut[j] - local[j] - s.body[j];
        z.variance[j] = .25;
        z.h[j][EKF_BODY + j] = 1.;
        for (unsigned k = 0; k < 3; ++k) {
            z.h[j][ROT_ERR + k] = cross[j][k];
            z.h[j][EKF_EARTH + k] = r[k][j];
        }
    }
    return fuse<EKF_MAG>(s, z);
}

unsigned gnss(EkfState& s, const NavPvt& g)
{
    constexpr uint32_t week = 604800000u;
    if ((g.fix != 3 && g.fix != 4) || g.sv < 6 || g.hacc_mm > 3000 || g.vacc_mm > 5000 ||
        g.tow_ms >= week)
        return EKF_INVALID;
    if (s.accepted[EKF_GNSS]) {
        const uint32_t forward = (g.tow_ms + week - s.last_tow) % week;
        if (!forward || forward > week / 2)
            return EKF_STALE;
    }
    const int64_t n = int64_t(g.lat_e7) - s.ref.lat0, e = int64_t(g.lon_e7) - s.ref.lon0;
    const int64_t down = int64_t(s.ref.alt0_mm) - g.msl_mm;
    if (n > 500000 || n < -500000 || e > 500000 || e < -500000 || down > 5000000 ||
        down < -5000000 || g.lat_e7 > 900000000 || g.lat_e7 < -900000000 || g.lon_e7 > 1800000000 ||
        g.lon_e7 < -1800000000)
        return EKF_INVALID;
    const double p[3] = {double(n) * .011131949, double(e) * .011131949 * s.ref.cos_lat,
                         double(down) * .001};
    Measurement<6> z;
    for (unsigned i = 0; i < 3; ++i) {
        const double sigma = (i == 2 ? g.vacc_mm : g.hacc_mm) * .001;
        z.variance[i] = square(sigma > .30 ? sigma : .30);
        z.residual[i] = p[i] - s.p[i];
        z.residual[i + 3] = g.vel_mm_s[i] * .001 - s.v[i];
        z.variance[i + 3] = .01;
        z.h[i][POS_ERR + i] = z.h[i + 3][VEL_ERR + i] = 1.;
    }
    const unsigned result = fuse<EKF_GNSS>(s, z);
    if (result == EKF_OK) {
        s.last_tow = g.tow_ms;
        s.gnss_age_us = 0;
    }
    return result;
}

unsigned rangefinder(EkfState& s, const EkfInput& in)
{
    if (!inside(in.range_m, .15, 40.))
        return EKF_INVALID;
    const Rotation r = dcm(s.q);
    if (r[2][2] < .7)
        return EKF_INHIBITED;
    const double height = s.terrain - s.p[2], c = r[2][2];
    Measurement<1> z;
    z.residual[0] = in.range_m - height / c;
    z.variance[0] = square(.05);
    z.h[0][EKF_TERRAIN] = 1. / c;
    z.h[0][POS_ERR + 2] = -1. / c;
    z.h[0][ROT_ERR] = height * r[2][1] / square(c);
    z.h[0][ROT_ERR + 1] = -height * r[2][0] / square(c);
    return fuse<EKF_RANGE>(s, z);
}

unsigned pressure(EkfState& s, const EkfInput& in)
{
#if OT_NAV_DIM == 24
    if (!inside(in.rho, .7, 1.5) || !inside(in.pitot.pa, -6900., 6900.))
        return EKF_INVALID;
    if (s.gnss_age_us > 300000u || !s.accepted[EKF_GNSS] || in.pitot.pa < 25.f)
        return EKF_INHIBITED;
    const Rotation r = dcm(s.q);
    const double air[3] = {s.v[0] - s.wind[0], s.v[1] - s.wind[1], s.v[2]};
    double body[3]{};
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = 0; j < 3; ++j)
            body[i] += r[j][i] * air[j];
    if (body[0] < 8.)
        return EKF_INHIBITED;
    const double dq = in.rho * body[0];
    Measurement<1> z;
    z.residual[0] = in.pitot.pa - .5 * dq * body[0];
    z.variance[0] = square(1.5) + square(.25 * dq);
    for (unsigned i = 0; i < 3; ++i)
        z.h[0][VEL_ERR + i] = dq * r[i][0];
    z.h[0][ROT_ERR + 1] = -dq * body[2];
    z.h[0][ROT_ERR + 2] = dq * body[1];
    for (unsigned i = 0; i < 2; ++i)
        z.h[0][EKF_WIND + i] = -dq * r[i][0];
    return fuse<EKF_PITOT>(s, z);
#else
    (void)s;
    (void)in;
    return EKF_UNSUPPORTED;
#endif
}

void count(uint32_t& n)
{
    if (n != UINT32_MAX)
        ++n;
}

bool advance(EkfState& s, const EkfInput& in)
{
    if (!healthy(s) || !predict(s, in.core.imu))
        return false;
    s.fresh = 0;
    const unsigned mask = (in.core.valid & (OBS_BARO | OBS_MAG | OBS_GPS)) |
                          (in.have_range ? 1u << EKF_RANGE : 0u) |
                          (in.have_pitot ? 1u << EKF_PITOT : 0u);
    for (unsigned i = 0; i < EKF_GROUPS; ++i) {
        if (!(mask & (1u << i)))
            continue;
        unsigned result = EKF_STALE;
        switch (i) {
        case EKF_BARO:
            if (in.core.baro.us == s.now)
                result = barometer(s, in.core.baro);
            break;
        case EKF_MAG:
            if (in.core.mag.us == s.now)
                result = magnetic(s, in.core.mag);
            break;
        case EKF_GNSS:
            if (in.core.gps.local_us == s.now)
                result = gnss(s, in.core.gps);
            break;
        case EKF_RANGE:
            if (in.range_us == s.now)
                result = rangefinder(s, in);
            break;
        case EKF_PITOT:
            if (in.pitot.us == s.now)
                result = pressure(s, in);
            break;
        }
        s.reason[i] = result;
        if (result == EKF_NUMERIC)
            return false;
        if (result == EKF_OK) {
            s.seen[i] = s.now;
            s.fresh |= 1u << i;
            count(s.accepted[i]);
        } else
            count(s.rejected[i]);
    }
    return healthy(s);
}
} // namespace

extern "C" bool ot_ekf_init(EkfState *s, const NavOrigin *o, uint32_t start)
{
    if (!s)
        return false;
    const NavOrigin ref = o ? *o : NavOrigin{};
    *s = EkfState{};
    if (!o || !inside(ref.cos_lat, .1, 1.) || !inside(ref.p0, 30000., 110000.) ||
        ref.lat0 < -900000000 || ref.lat0 > 900000000 || ref.lon0 < -1800000000 ||
        ref.lon0 > 1800000000)
        return false;
    for (unsigned i = 0; i < 3; ++i)
        s->earth[i] = ref.field[i];
    if (!inside(norm3(s->earth), 100., 6400.))
        return false;
    s->ref = ref;
    s->q[0] = 1.;
    s->now = start;
    s->gnss_age_us = UINT32_MAX;
    // A local field prior is necessary: the field and hard iron cannot be
    // separated from one stationary attitude alone.
    constexpr double variance[7] = {4., .25, .0025, .01, .0001, .04, .09};
    for (unsigned i = 0; i < EKF_TERRAIN; ++i)
        s->cov[i][i] = variance[i / 3];
    s->cov[EKF_TERRAIN][EKF_TERRAIN] = 400.;
    for (unsigned i = EKF_WIND; i < N; ++i)
        s->cov[i][i] = 25.;
    s->started = true;
    return true;
}

extern "C" bool ot_ekf_step(EkfState *s, const EkfInput *in)
{
    if (!s || !s->started || s->failed)
        return false;
    EkfState next = *s;
    if (!in || !advance(next, *in)) {
        for (unsigned i = 0; i < EKF_GROUPS; ++i)
            if (next.reason[i] == EKF_NUMERIC)
                s->reason[i] = EKF_NUMERIC;
        s->failed = true;
        s->fresh = 0;
        return false;
    }
    *s = next;
    return true;
}
