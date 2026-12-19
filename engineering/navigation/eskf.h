/* SPDX-License-Identifier: GPL-3.0-or-later
 * Caller-owned estimator snapshots for host simulation. No device access.
 * All components of a build must agree on OT_NAV_DIM. */
#ifndef OT_NAV_ESKF_H
#define OT_NAV_ESKF_H
#include "nav15.h"
#if OT_NAV_DIM != 22 && OT_NAV_DIM != 24
#error "Select 22 or 24 error states"
#endif

enum { EKF_EARTH = 15, EKF_BODY = 18, EKF_TERRAIN = 21, EKF_WIND = 22 };
enum { EKF_BARO = 0, EKF_MAG, EKF_GNSS, EKF_RANGE, EKF_PITOT, EKF_GROUPS };
enum {
    EKF_OK = 0,
    EKF_STALE,
    EKF_INVALID,
    EKF_OUTLIER,
    EKF_INHIBITED,
    EKF_UNSUPPORTED,
    EKF_NUMERIC
};

typedef struct {
    NavInput core; /* IMU and time-aligned barometer, magnetometer, GNSS */
    uint32_t range_us;
    double range_m; /* body +Z slant range to a locally horizontal plane */
    Pressure pitot; /* axial differential pressure, Pa */
    double rho;     /* externally supplied air density, kg/m^3 */
    bool have_range, have_pitot;
} EkfInput;

typedef struct {
    double p[3], v[3], q[4], ba[3], bg[3]; /* FRD to NED, scalar first */
    double earth[3], body[3], terrain;     /* microtesla and NED down in m */
#if OT_NAV_DIM == 24
    double wind[2]; /* north and east in m/s */
#endif
    double cov[OT_NAV_DIM][OT_NAV_DIM];
    NavOrigin ref;
    uint32_t now, seen[EKF_GROUPS], accepted[EKF_GROUPS], rejected[EKF_GROUPS], last_tow;
    uint32_t gnss_age_us;
    unsigned fresh; /* accepted on this tick, bit per observation group */
    unsigned reason[EKF_GROUPS];
    double nis[EKF_GROUPS]; /* latest tested normalized innovation squared */
    bool started, failed;
} EkfState;

#ifdef __cplusplus
extern "C" {
#endif
/* Different C symbols guard against linking unlike covariance layouts. */
#if OT_NAV_DIM == 22
#define ot_ekf_init ot_ekf22_init
#define ot_ekf_step ot_ekf22_step
#else
#define ot_ekf_init ot_ekf24_init
#define ot_ekf_step ot_ekf24_step
#endif
bool ot_ekf_init(EkfState *state, const NavOrigin *origin, uint32_t start_us);
bool ot_ekf_step(EkfState *state, const EkfInput *input);
#ifdef __cplusplus
}
#endif
#endif
