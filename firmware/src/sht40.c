#include "sht40.h"

#include <errno.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(sht40, LOG_LEVEL_WRN);

#define SHT40_CMD_MEAS_HIGH_PREC  0xFDU

static uint8_t sht40_crc8(const uint8_t *data, size_t len)
{
	uint8_t crc = 0xFFU;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			if (crc & 0x80U) {
				crc = (uint8_t)((crc << 1) ^ 0x31U);
			} else {
				crc = (uint8_t)(crc << 1);
			}
		}
	}
	return crc;
}

int sht40_read(const struct device *i2c_dev, int16_t *temp_c_x100, uint16_t *rh_x100)
{
	if (!device_is_ready(i2c_dev)) {
		return -ENODEV;
	}

	uint8_t cmd = SHT40_CMD_MEAS_HIGH_PREC;
	int err = i2c_write(i2c_dev, &cmd, 1, SHT40_I2C_ADDR);

	if (err != 0) {
		return err;
	}

	/* High repeatability max measurement duration is 8.3 ms */
	k_msleep(10);

	uint8_t raw[6] = { 0 };

	err = i2c_read(i2c_dev, raw, sizeof(raw), SHT40_I2C_ADDR);
	if (err != 0) {
		return err;
	}

	if (sht40_crc8(&raw[0], 2) != raw[2] || sht40_crc8(&raw[3], 2) != raw[5]) {
		LOG_WRN("SHT40 CRC mismatch");
		return -EIO;
	}

	uint16_t t_ticks = ((uint16_t)raw[0] << 8) | raw[1];
	uint16_t rh_ticks = ((uint16_t)raw[3] << 8) | raw[4];

	/* T(C) = -45 + 175 * t_ticks / 65535 -> in 0.01 C */
	int32_t t_x100 = -4500 + (int32_t)(((int64_t)17500 * t_ticks + 32767) / 65535);
	/* RH(%) = -6 + 125 * rh_ticks / 65535 -> in 0.01 %RH */
	int32_t r_x100 = -600 + (int32_t)(((int64_t)12500 * rh_ticks + 32767) / 65535);

	if (r_x100 < 0) {
		r_x100 = 0;
	} else if (r_x100 > 10000) {
		r_x100 = 10000;
	}

	*temp_c_x100 = (int16_t)t_x100;
	*rh_x100 = (uint16_t)r_x100;
	return 0;
}
