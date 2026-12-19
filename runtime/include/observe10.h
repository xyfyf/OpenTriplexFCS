/* Offline observation chain only. One state per simulated lane. */
#ifndef T6_OBSERVE10_H
#define T6_OBSERVE10_H
/* Builds without OT_NAV_DIM and historical builds retain the original layout. */
#ifndef OT_NAV_DIM
#define OT_NAV_DIM 15
#endif
#if OT_NAV_DIM == 15
#include "nav15.h"
typedef Nav15 O10NavState;
typedef NavInput O10NavInput;
typedef float O10NavReal;
#else
#include "eskf.h"
typedef EkfState O10NavState;
typedef EkfInput O10NavInput;
typedef double O10NavReal;
#endif

typedef struct {
    double p[3], v[3], q[4], omega[3], specific_force[3];
} O10Truth;

enum {
    O10_NORMAL, O10_IMU_IO, O10_GNSS_GAP, O10_GNSS_CRC,
    O10_BARO_BAD, O10_MAG_OVERRUN, O10_DP_STALE, O10_I2C_IO,
    O12_BARO_IO, O12_MAG_IO, O12_DP_IO, O12_FAULT_COUNT
};
enum {
    O10_BARO = 0, O10_MAG, O10_GNSS, O10_IMU, O10_DP, O10_DEVICES
};
enum {
    O10_OK, O10_INPUT, O10_ORDER, O10_SENSOR, O10_FILTER, O10_EXPIRED
};
typedef struct {
    /* Public diagnostics. Status S_WAIT means no new sample on this tick. */
    unsigned lane, next, reason, degraded;
    uint32_t now, age_us[3], errors[O10_DEVICES], samples[O10_DEVICES];
    SResult status[O10_DEVICES];
    bool initialized, available, latched;
    double airspeed_m_s;
    Pressure differential;
    ImuCal cal;
    ImuData imu;
    O10NavState nav;
    /* Local synthetic devices and fixed-lag correction history. */
#if OT_NAV_DIM != 15
    uint32_t range_rng;
#endif
#if OT_NAV_DIM == 24
    double air_density; /* external density estimate, kg/m^3, default 1.225 */
#endif
    uint32_t rng[O10_DEVICES];
    uint8_t icm[128], lis[128], bmp_reg[256], dp[4];
    Bmp bmp;
    Ubx ubx;
    bool fail_spi;
    uint8_t blocked_i2c; /* 0 none, a 7-bit branch address, or 0xff for the shared bus */
    /* Scratch for one pending barometer conversion. Extended filters reuse
     * it during replay. Never depend on its contents after the window closes. */
    O10NavState prior;
    O10NavInput history[4];
    unsigned used;
} O10State;

/* Lanes 0..2. Use one consecutive frame per 5 ms tick starting at zero.
   A false result leaves all four output arrays untouched. */
#ifdef __cplusplus
extern "C" {
#endif
void o10_reset(O10State *s, unsigned lane);
bool o10_step(O10State *s, unsigned frame, const O10Truth *truth, unsigned fault,
              double p[3], double v[3], double q[4], double omega[3]);
/* Rotate a fresh, calibrated accelerometer sample into navigation down. */
bool o11_down_accel(const O10State *s,double *value);
/* Optional differential pressure stimulus for a moving SIL vehicle.
 * The 24-state estimator uses time-aligned readings from the pitot driver. */
bool o11_step_air(O10State *s,unsigned frame,const O10Truth *truth,unsigned fault,
                  double pressure_pa,double p[3],double v[3],double q[4],double omega[3]);
#ifdef __cplusplus
}
#endif
#endif
