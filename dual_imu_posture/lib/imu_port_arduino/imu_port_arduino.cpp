#include <Arduino.h>
#include <Wire.h>

#include "imu_port_arduino.h"

static int i2c_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint32_t len)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return INV_IMU_ERROR_TRANSPORT;

  uint32_t n = 0;
  Wire.requestFrom((int)addr, (int)len);
  while (Wire.available() && n < len) buf[n++] = (uint8_t)Wire.read();
  return (n == len) ? INV_IMU_OK : INV_IMU_ERROR_TRANSPORT;
}

static int i2c_write(uint8_t addr, uint8_t reg, const uint8_t *buf, uint32_t len)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  for (uint32_t i = 0; i < len; i++) Wire.write(buf[i]);
  return (Wire.endTransmission(true) == 0) ? INV_IMU_OK : INV_IMU_ERROR_TRANSPORT;
}

static void sleep_us_cb(uint32_t us) { delayMicroseconds(us); }

// 固化两套回调（避免共享 addr）
static int read_68(uint8_t reg, uint8_t *buf, uint32_t len)  { return i2c_read(0x68, reg, buf, len); }
static int write_68(uint8_t reg, const uint8_t *buf, uint32_t len) { return i2c_write(0x68, reg, buf, len); }
static int read_69(uint8_t reg, uint8_t *buf, uint32_t len)  { return i2c_read(0x69, reg, buf, len); }
static int write_69(uint8_t reg, const uint8_t *buf, uint32_t len) { return i2c_write(0x69, reg, buf, len); }

static int setup_like_vendor(inv_imu_device_t *imu, uint8_t addr)
{
  int rc = INV_IMU_OK;
  uint8_t whoami = 0;

  // transport
  if (addr == 0x68) {
    imu->transport.read_reg  = read_68;
    imu->transport.write_reg = write_68;
  } else if (addr == 0x69) {
    imu->transport.read_reg  = read_69;
    imu->transport.write_reg = write_69;
  } else {
    return INV_IMU_ERROR_BAD_ARG;
  }
  imu->transport.serif_type = UI_I2C;
  imu->transport.sleep_us   = sleep_us_cb;

  sleep_us_cb(3000);

  // WHOAMI
  rc = inv_imu_get_who_am_i(imu, &whoami);
  if (rc) return rc;
  if (whoami != INV_IMU_WHOAMI) return INV_IMU_ERROR;

  // Soft reset
  rc = inv_imu_soft_reset(imu);
  if (rc) return rc;

  // === 按商家 basic_read_reg.c：FSR 4g / 1000dps, ODR 200Hz, BW div4, LN ===
  rc |= inv_imu_set_accel_fsr(imu, ACCEL_CONFIG0_ACCEL_UI_FS_SEL_4_G);
  rc |= inv_imu_set_gyro_fsr(imu,  GYRO_CONFIG0_GYRO_UI_FS_SEL_1000_DPS);

  rc |= inv_imu_set_accel_frequency(imu, ACCEL_CONFIG0_ACCEL_ODR_200_HZ);
  rc |= inv_imu_set_gyro_frequency(imu,  GYRO_CONFIG0_GYRO_ODR_200_HZ);

  rc |= inv_imu_set_accel_ln_bw(imu, IPREG_SYS2_REG_131_ACCEL_UI_LPFBW_DIV_4);
  rc |= inv_imu_set_gyro_ln_bw(imu,  IPREG_SYS1_REG_172_GYRO_UI_LPFBW_DIV_4);

  rc |= inv_imu_select_accel_lp_clk(imu, SMC_CONTROL_0_ACCEL_LP_CLK_RCOSC);

  rc |= inv_imu_set_accel_mode(imu, PWR_MGMT0_ACCEL_MODE_LN);
  rc |= inv_imu_set_gyro_mode(imu,  PWR_MGMT0_GYRO_MODE_LN);

  return rc;
}

int imu_port_begin(ImuPortDevice *d, uint8_t i2c_addr)
{
  if (!d) return INV_IMU_ERROR_BAD_ARG;
  d->i2c_addr = i2c_addr;

  static bool wire_inited = false;
  if (!wire_inited) {
    Wire.begin();
    Wire.setClock(400000);
    wire_inited = true;
  }

  return setup_like_vendor(&d->dev, i2c_addr);
}

int imu_port_read_register_data(ImuPortDevice *d, inv_imu_sensor_data_t *out)
{
  if (!d || !out) return INV_IMU_ERROR_BAD_ARG;
  return inv_imu_get_register_data(&d->dev, out);
}

int imu_port_get_scaled(ImuPortDevice *d, float accel_mg[3], float gyro_dps[3], float *temp_c)
{
  inv_imu_sensor_data_t raw;
  int rc = imu_port_read_register_data(d, &raw);
  if (rc) return rc;

  // scaling matches: accel FSR=4g, gyro FSR=1000dps
  accel_mg[0] = (float)(raw.accel_data[0] * 4.0f) / 32.768f;
  accel_mg[1] = (float)(raw.accel_data[1] * 4.0f) / 32.768f;
  accel_mg[2] = (float)(raw.accel_data[2] * 4.0f) / 32.768f;

  gyro_dps[0]  = (float)raw.gyro_data[0] * 1000.0f / 32768.0f;
  gyro_dps[1]  = (float)raw.gyro_data[1] * 1000.0f / 32768.0f;
  gyro_dps[2]  = (float)raw.gyro_data[2] * 1000.0f / 32768.0f;

  if (temp_c) {
    // 若你的 inv_imu_sensor_data_t 有 temp_data 字段（商家示例有）
    *temp_c = 25.0f + ((float)raw.temp_data / 128.0f);
  }
  return INV_IMU_OK;
}
