/* Experimental sensor frontend. One context per physical sensor set. */
#ifndef T6_SENSOR_API_H
#define T6_SENSOR_API_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "fcc.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S_OK, S_WAIT, S_IO, S_ID, S_CONFIG, S_TIMEOUT, S_CLIP, S_BAD,
    S_STALE, S_OVERRUN, S_CHECKSUM, S_NOFIX, S_COUNT
} SResult;

/* spi: one full-duplex transaction, CS held across every byte.
 * i2c: 7-bit address, optional write then optional repeated-START read.
 * On success the backend must have transferred every requested byte.
 * sleep_us is only used during startup. Calls are synchronous. */
typedef struct {
    void *ctx;
    bool (*spi)(void *,const uint8_t *,uint8_t *,size_t);
    bool (*i2c)(void *,uint8_t,const uint8_t *,size_t,uint8_t *,size_t);
    bool (*sleep_us)(void *,uint32_t);
} SensorBus;

typedef struct { float a[3],w[3],temp_c; uint32_t us; } ImuData;
typedef struct { float pa,temp_c; uint32_t us; } Pressure;
typedef struct { float ut[3]; uint32_t us; } Magnetic;
typedef struct { uint8_t addr; bool busy; uint32_t since; int32_t k[12]; } Bmp;
typedef struct {
    uint32_t tow_ms,local_us,hacc_mm,vacc_mm;
    int32_t lat_e7,lon_e7,msl_mm,vel_mm_s[3];
    uint8_t sv,fix;
} NavPvt;
typedef struct {
    uint8_t phase,hdr[4],payload[92],a,b,received_a;
    uint16_t pos;
    uint32_t last_byte_us,good,bad,discarded;
    bool have;
    NavPvt last;
} Ubx;

SResult icm_init(const SensorBus *);
SResult icm_config_check(const SensorBus *);
SResult icm_read(const SensorBus *,uint32_t,ImuData *);
SResult bmp_init(Bmp *,const SensorBus *,uint8_t);
SResult bmp_trigger(Bmp *,const SensorBus *,uint32_t);
SResult bmp_read(Bmp *,const SensorBus *,uint32_t,Pressure *);
SResult bmp_convert(const Bmp *,uint32_t,uint32_t,Pressure *);
SResult lis_init(const SensorBus *,uint8_t);
SResult lis_read(const SensorBus *,uint8_t,uint32_t,Magnetic *);
SResult dp_read(const SensorBus *,uint32_t,Pressure *);
SResult ubx_push(Ubx *,uint8_t,uint32_t);
bool ubx_valid(const Ubx *,uint32_t);

typedef struct {
    int8_t axis[3]; /* signed, one-based sensor axis per FRD body axis */
    float a_bias[3],w_bias[3],a_scale[3],w_scale[3],w_slope[3],ref_c;
} ImuCal;
void cal_identity(ImuCal *);
bool cal_valid(const ImuCal *);
SResult cal_apply(const ImuCal *,const ImuData *,ImuData *);

typedef struct {
    float rpy[3],p0;
    uint32_t prev_us;
    bool aligned,baseline;
} HoverAhrs;
typedef struct {
    Bmp bmp;
    ImuCal cal;
    HoverAhrs filter;
    ImuData imu;
    Pressure air;
    uint32_t next_check;
    bool initialized,has_air;
    SResult imu_status,air_status,last_status;
    uint32_t counts[S_COUNT],accepted,consecutive_bad;
} Frontend;
SResult frontend_init(Frontend *,const SensorBus *,const ImuCal *,uint8_t);
SResult frontend_step(Frontend *,const SensorBus *,uint32_t,Sample *);
SResult hover_observe(HoverAhrs *,const ImuData *,const Pressure *,Sample *);
uint32_t gather_snapshot(Frontend [SOURCES],const SensorBus [SOURCES],Snapshot *);
#ifdef __cplusplus
}
#endif
#endif

