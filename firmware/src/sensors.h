#ifndef SENSORS_H_
#define SENSORS_H_

#include <stdbool.h>
#include <stdint.h>
#include "app_types.h"

int sensors_init(const struct co_cal_config *cfg);
int sensors_reconfigure_afe(enum lmp_gain_idx gain_idx, bool fet_short);

/*
 * Performs one sampling step:
 *  - Interleaved 16x single-channel SAADC on CO_VOUT (AIN0) & AFE_VDD (AIN1)
 *  - Switched VBAT divider (AIN2) every 10 s or on VBUS transition
 *  - SHT40 T/RH with CRC-8 every 10 s (fault-isolated from LMP91000)
 *  - Periodic LMP91000 register readback check every 30 s
 *  - Monotonic dt-based EMA filter + explicit measurement state machine
 */
void sensors_sample(const struct co_cal_config *cfg, bool force_slow,
		    struct co_telemetry *out);

/* Capture current ratiometric zero (CO_VOUT / AFE_VDD * 10000) if AFE valid */
int sensors_capture_zero_ratio(uint16_t *zero_ratio_x10000_out);

/* Compute span sensitivity (0.1 uV/ppm) from live reading and known reference gas */
int sensors_capture_span(const struct co_cal_config *cfg, uint16_t ref_ppm_x10,
			 uint16_t *span_uv_per_ppm_x10_out);

/* Reset EMA filter after zero/span calibration so new readings reflect immediately */
void sensors_reset_filter(void);

/* Electronic health check (returns 0 if AFE + SHT40 + VBAT OK; NOT a gas test) */
uint8_t sensors_run_electronic_check(enum lmp_gain_idx gain_idx, bool fet_short);

#endif /* SENSORS_H_ */
