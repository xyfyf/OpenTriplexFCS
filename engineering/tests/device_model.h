#ifndef DEVICE_MODEL_H
#define DEVICE_MODEL_H
#include "sensors.h"
typedef struct {
    uint8_t imu[128],bmp[256],mag[128],dp[4],pending[6];
    uint32_t delay,spi_count,i2c_count;
    bool fail_spi,fail_i2c,no_reset,wrong_cfg,busy;
} Devices;
#ifdef __cplusplus
extern "C" {
#endif
void devices_init(Devices *,SensorBus *);
void devices_raw(Devices *,const uint8_t *);
#ifdef __cplusplus
}
#endif
#endif
