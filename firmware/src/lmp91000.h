#ifndef LMP91000_H_
#define LMP91000_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include "app_types.h"

#define LMP91000_I2C_ADDR   0x48

/* TI LMP91000 register map (datasheet SNAS506H §7.6) */
#define LMP_REG_STATUS      0x00
#define LMP_REG_LOCK        0x01
#define LMP_REG_TIACN       0x10
#define LMP_REG_REFCN       0x11
#define LMP_REG_MODECN      0x12

/*
 * TIACN [4:2] TIA_GAIN, [1:0] R_LOAD:
 *   0b101 (5) = 35 kOhm, 0b110 (6) = 120 kOhm, 0b111 (7) = 350 kOhm
 *   R_LOAD 0b01 = 33 Ohm (paired with R13=470 Ohm -> ~503 Ohm total load)
 */
#define LMP_TIACN_35K_33R   0x15U /* (5 << 2) | 1 */
#define LMP_TIACN_120K_33R  0x19U /* (6 << 2) | 1 */
#define LMP_TIACN_350K_33R  0x1DU /* (7 << 2) | 1 */

/*
 * REFCN:
 *   bit7   REF_SOURCE = 1 (External VREF = AFE_VDD)
 *   bit6:5 INT_Z      = 00 (20% of VREF -> ~600 mV nominal zero)
 *   bit4   BIAS_SIGN  = 1 (positive, unused at 0%)
 *   bit3:0 BIAS       = 0000 (0% zero-bias for ME2-CO)
 */
#define LMP_REFCN_EXT_20PCT_0BIAS  0x90U

/*
 * MODECN:
 *   bit7   FET_SHORT  = 0 (normal) / 1 (short WE-RE for storage)
 *   bit2:0 OP_MODE    = 011 (3-lead amperometric cell; CE bridged to RE on Rev.C1)
 *                       000 (deep sleep)
 */
#define LMP_MODECN_3LEAD_ACTIVE    0x03U
#define LMP_MODECN_STORAGE_SHORT   0x80U

int lmp91000_configure(const struct device *i2c_dev, enum lmp_gain_idx gain_idx, bool fet_short);
int lmp91000_verify(const struct device *i2c_dev, enum lmp_gain_idx gain_idx, bool fet_short);
uint32_t lmp91000_gain_ohms(enum lmp_gain_idx gain_idx);
uint16_t lmp91000_default_span_uv_per_ppm_x10(enum lmp_gain_idx gain_idx);

#endif /* LMP91000_H_ */
