#include "lmp91000.h"

#include <errno.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(lmp91000, LOG_LEVEL_INF);

static uint8_t gain_to_tiacn(enum lmp_gain_idx gain_idx)
{
	switch (gain_idx) {
	case LMP_GAIN_35K:
		return LMP_TIACN_35K_33R;
	case LMP_GAIN_120K:
		return LMP_TIACN_120K_33R;
	case LMP_GAIN_350K:
	default:
		return LMP_TIACN_350K_33R;
	}
}

uint32_t lmp91000_gain_ohms(enum lmp_gain_idx gain_idx)
{
	switch (gain_idx) {
	case LMP_GAIN_35K:
		return 35000U;
	case LMP_GAIN_120K:
		return 120000U;
	case LMP_GAIN_350K:
	default:
		return 350000U;
	}
}

/*
 * Winsen ME2-CO-Phi14x5 nominal sensitivity: ~2.2 nA/ppm (range 1.2-3.5 nA/ppm).
 * Returns default sensitivity in 0.1 uV/ppm BEFORE individual gas span calibration.
 */
uint16_t lmp91000_default_span_uv_per_ppm_x10(enum lmp_gain_idx gain_idx)
{
	switch (gain_idx) {
	case LMP_GAIN_35K:
		return 770U;  /* 2.2 nA/ppm * 35 kOhm = 77.0 uV/ppm */
	case LMP_GAIN_120K:
		return 2640U; /* 2.2 nA/ppm * 120 kOhm = 264.0 uV/ppm */
	case LMP_GAIN_350K:
	default:
		return 7700U; /* 2.2 nA/ppm * 350 kOhm = 770.0 uV/ppm */
	}
}

static int lmp_write_reg(const struct device *i2c_dev, uint8_t reg, uint8_t val)
{
	uint8_t buf[2] = { reg, val };

	return i2c_write(i2c_dev, buf, sizeof(buf), LMP91000_I2C_ADDR);
}

static int lmp_read_reg(const struct device *i2c_dev, uint8_t reg, uint8_t *val)
{
	return i2c_write_read(i2c_dev, LMP91000_I2C_ADDR, &reg, 1, val, 1);
}

static int lmp_wait_ready(const struct device *i2c_dev)
{
	uint8_t status = 0;

	for (int attempt = 0; attempt < 10; attempt++) {
		int err = lmp_read_reg(i2c_dev, LMP_REG_STATUS, &status);

		if (err != 0) {
			return err;
		}
		if ((status & 0x01U) == 0x01U) {
			return 0;
		}
		k_msleep(2);
	}
	return -EBUSY;
}

int lmp91000_configure(const struct device *i2c_dev, enum lmp_gain_idx gain_idx, bool fet_short)
{
	if (!device_is_ready(i2c_dev)) {
		return -ENODEV;
	}

	int err = lmp_wait_ready(i2c_dev);

	if (err != 0) {
		LOG_ERR("LMP91000 not ready (err=%d)", err);
		return err;
	}

	uint8_t tiacn = gain_to_tiacn(gain_idx);
	uint8_t refcn = LMP_REFCN_EXT_20PCT_0BIAS;
	uint8_t modecn = fet_short ? LMP_MODECN_STORAGE_SHORT : LMP_MODECN_3LEAD_ACTIVE;

	/* Unlock write-protected TIACN & REFCN registers */
	err = lmp_write_reg(i2c_dev, LMP_REG_LOCK, 0x00U);
	if (err != 0) {
		return err;
	}

	err = lmp_write_reg(i2c_dev, LMP_REG_TIACN, tiacn);
	if (err != 0) {
		return err;
	}

	err = lmp_write_reg(i2c_dev, LMP_REG_REFCN, refcn);
	if (err != 0) {
		return err;
	}

	/* Re-lock TIACN & REFCN */
	err = lmp_write_reg(i2c_dev, LMP_REG_LOCK, 0x01U);
	if (err != 0) {
		return err;
	}

	/* MODECN is not lock-protected; write and verify explicitly */
	err = lmp_write_reg(i2c_dev, LMP_REG_MODECN, modecn);
	if (err != 0) {
		return err;
	}

	err = lmp91000_verify(i2c_dev, gain_idx, fet_short);
	if (err == 0) {
		LOG_INF("LMP91000 configured: TIACN=0x%02x REFCN=0x%02x MODECN=0x%02x",
			tiacn, refcn, modecn);
	}
	return err;
}

int lmp91000_verify(const struct device *i2c_dev, enum lmp_gain_idx gain_idx, bool fet_short)
{
	uint8_t status = 0, lock = 0, tiacn = 0, refcn = 0, modecn = 0;
	int err;

	err = lmp_read_reg(i2c_dev, LMP_REG_STATUS, &status);
	if (err != 0) {
		return err;
	}
	err = lmp_read_reg(i2c_dev, LMP_REG_LOCK, &lock);
	if (err != 0) {
		return err;
	}
	err = lmp_read_reg(i2c_dev, LMP_REG_TIACN, &tiacn);
	if (err != 0) {
		return err;
	}
	err = lmp_read_reg(i2c_dev, LMP_REG_REFCN, &refcn);
	if (err != 0) {
		return err;
	}
	err = lmp_read_reg(i2c_dev, LMP_REG_MODECN, &modecn);
	if (err != 0) {
		return err;
	}

	uint8_t exp_tiacn = gain_to_tiacn(gain_idx);
	uint8_t exp_refcn = LMP_REFCN_EXT_20PCT_0BIAS;
	uint8_t exp_modecn = fet_short ? LMP_MODECN_STORAGE_SHORT : LMP_MODECN_3LEAD_ACTIVE;

	if ((status & 0x01U) != 0x01U ||
	    (lock & 0x01U) != 0x01U ||
	    (tiacn & 0x1FU) != exp_tiacn ||
	    refcn != exp_refcn ||
	    (modecn & 0x87U) != exp_modecn) {
		LOG_ERR("LMP91000 readback mismatch: ST=0x%02x LK=0x%02x TIA=0x%02x(exp 0x%02x) REF=0x%02x MODE=0x%02x(exp 0x%02x)",
			status, lock, tiacn, exp_tiacn, refcn, modecn, exp_modecn);
		return -EIO;
	}

	return 0;
}
