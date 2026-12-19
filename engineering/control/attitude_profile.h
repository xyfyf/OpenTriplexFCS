/* SPDX-License-Identifier: GPL-3.0-or-later
 * One lane's last published reference for one attitude axis. */
#ifndef OT_ATTITUDE_PROFILE_H
#define OT_ATTITUDE_PROFILE_H
#include <stdint.h>
typedef struct {
    double angle_rad;
    double rate_rad_s;
} OtAttitudeProfile;

/* Both zero keep the original rate-only reference. Otherwise each
 * angular acceleration is in [0.10, 10] rad/s^2. */
typedef struct {
    double roll_accel_rad_s2, pitch_accel_rad_s2;
} OtAttitudeLimits;

typedef struct {
    unsigned active;
    uint32_t frame;
    OtAttitudeProfile roll, pitch;
} OtAttitudeHistory;

enum OtProfileFlag {
    OT_PROFILE_ACTIVE = 1u,
    OT_PROFILE_RESET = 2u,
    OT_PROFILE_ROLL_RECOVERY = 4u,
    OT_PROFILE_PITCH_RECOVERY = 8u
};
/* Origin is the previous accepted reference or measured alignment
 * at startup. Issued is the end-of-frame reference entering attitude control. */
typedef struct {
    unsigned flags;
    OtAttitudeHistory origin, issued;
    double roll_target_rad, pitch_target_rad, roll_target_rate_rad_s;
    double roll_feed_rad_s, pitch_feed_rad_s;
} OtAttitudeReport;
#endif
