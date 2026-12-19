/* Legacy 15-error-state baseline and shared host observation types. */
#ifndef T6_SHADOW_NAV_H
#define T6_SHADOW_NAV_H
#include "sensors.h"
enum { NERR=15, POS_ERR=0, VEL_ERR=3, ROT_ERR=6, BA_ERR=9, BG_ERR=12 };
enum { OBS_BARO=1, OBS_MAG=2, OBS_GPS=4 };
typedef struct {
    int32_t lat0,lon0,alt0_mm;
    float cos_lat,p0,field[3];
} NavOrigin;
typedef struct {
    float p[3],v[3],q[4],ba[3],bg[3],cov[NERR][NERR];
    NavOrigin ref;
    uint32_t now,seen[3],accepted[3],rejected[3],last_tow;
    unsigned fresh;
    bool started,failed;
} Nav15;
typedef struct {
    ImuData imu;
    Pressure baro;
    Magnetic mag;
    NavPvt gps;
    unsigned valid;
} NavInput;
#ifdef __cplusplus
extern "C" {
#endif
bool nav15_init(Nav15 *,const NavOrigin *,uint32_t);
bool nav15_step(Nav15 *,const NavInput *);
#ifdef __cplusplus
}
#endif
#endif
