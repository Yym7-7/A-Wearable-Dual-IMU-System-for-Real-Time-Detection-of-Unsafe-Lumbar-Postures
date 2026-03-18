#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
#include "inv_imu_driver.h"
#include "inv_imu_defs.h"
#include "inv_imu_transport.h"
#ifdef __cplusplus
}
#endif

typedef struct {
  inv_imu_device_t dev;
  uint8_t i2c_addr; // 0x68 or 0x69
} ImuPortDevice;

int imu_port_begin(ImuPortDevice *d, uint8_t i2c_addr);
int imu_port_read_register_data(ImuPortDevice *d, inv_imu_sensor_data_t *out);

// 参照商家 basic_read_reg.c 的 scaling（FSR 4g / 1000dps）
int imu_port_get_scaled(ImuPortDevice *d, float accel_mg[3], float gyro_dps[3], float *temp_c);
