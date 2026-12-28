#ifndef SHT40_H_
#define SHT40_H_

#include <stdint.h>
#include <zephyr/device.h>

#define SHT40_I2C_ADDR  0x44 /* SHT40-AD1B-R3 (C2848306) */

/*
 * Performs a single high-repeatability T/RH measurement with CRC-8 verification.
 * temp_c_x100: temperature in 0.01 degC
 * rh_x100:     relative humidity in 0.01 %RH (clamped 0..10000)
 */
int sht40_read(const struct device *i2c_dev, int16_t *temp_c_x100, uint16_t *rh_x100);

#endif /* SHT40_H_ */
