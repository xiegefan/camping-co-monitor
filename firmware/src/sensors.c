#include "sensors.h"
#include "lmp91000.h"
#include "oled_ui.h"
#include "sht40.h"

#include <errno.h>
#include <math.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(sensors, LOG_LEVEL_INF);

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

static const struct device *const g_i2c0 = DEVICE_DT_GET(DT_NODELABEL(i2c0));

static const struct adc_dt_spec g_adc_co   = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 0);
static const struct adc_dt_spec g_adc_vdd  = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 1);
static const struct adc_dt_spec g_adc_vbat = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 2);

static const struct gpio_dt_spec g_vbat_en   = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, vbat_adc_en_gpios);
static const struct gpio_dt_spec g_vbus_det  = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, vbus_det_gpios);
static const struct gpio_dt_spec g_chg_stat  = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, chg_stat_gpios);
static const struct gpio_dt_spec g_chg_stdby = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, chg_stdby_gpios);

/* Interleaved software averaging count (strictly single-channel per SAADC read!) */
#define SAADC_INTERLEAVE_N      16
#define SAADC_VBAT_AVG_N        4
#define SAADC_RECAL_INTERVAL_MS (10 * 60 * 1000LL)

/* Plausibility bounds on CO_VOUT (nominal INT_Z = 20% * 3000 mV = 600 mV) */
#define CO_VOUT_MIN_MV          350U
#define CO_VOUT_OVERRANGE_MV    2800U
#define AFE_VDD_MIN_MV          2700U
#define AFE_VDD_MAX_MV          3300U

/* Safe LiPo charging advisory window (10.00..35.00 C) */
#define CHG_TEMP_MIN_X100       1000
#define CHG_TEMP_MAX_X100       3500

/* EMA smoothing time constant (seconds) — monotonic dt independent */
#define CO_EMA_TAU_S            6.0f

/* VBAT sampling cadence: 60 s at rest (saves 6x divider power + avoids OLED sag),
 * 10 s on USB charging, 120 s fallback if OLED stays continuously awake on battery. */
#define VBAT_REST_INTERVAL_MS   60000LL
#define VBAT_CHG_INTERVAL_MS    10000LL
#define VBAT_AWAKE_FALLBACK_MS  120000LL
#define VBAT_EMA_ALPHA          0.25f

static bool g_afe_ok;
static bool g_fet_short;
static enum lmp_gain_idx g_gain_idx = LMP_GAIN_350K;
static int64_t g_last_saadc_cal_ms;
static int64_t g_last_slow_ms;
static int64_t g_last_vbat_ms;
static int64_t g_last_verify_ms;
static int64_t g_last_sample_ms;
static int16_t g_last_cal_temp_x100 = TEMP_C_X100_INVALID;

static bool g_ema_init;
static bool g_sample_fresh; /* True ONLY after a coherent, healthy conversion at current gain */
static float g_co_ema_ppm_x10;
static int32_t g_last_co_uv;
static int32_t g_last_vdd_uv;

static int16_t g_cached_temp_x100 = TEMP_C_X100_INVALID;
static uint16_t g_cached_rh_x100 = RH_X100_INVALID;
static uint16_t g_cached_vbat_mv = 3700U;
static float g_vbat_ema_mv = 3700.0f;
static bool g_vbat_init;
static bool g_vbat_raw_low;
static bool g_sht_ok;
static bool g_prev_vbus;

/*
 * Single-channel SAADC conversion -> microvolts.
 * Internal ref = 600 mV, Gain = 1/6 -> full scale = 3600 mV = 3,600,000 uV at 4096 counts.
 * Uses strictly single-channel sequence (oversampling=0) per NCS v3.4.3 adc_nrfx_saadc.c.
 */
static int saadc_read_single_uv(const struct adc_dt_spec *spec, bool calibrate, int32_t *uv_out)
{
	int16_t raw = 0;
	struct adc_sequence seq = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
		.calibrate = calibrate,
	};

	(void)adc_sequence_init_dt(spec, &seq);
	int err = adc_read_dt(spec, &seq);

	if (err != 0) {
		return err;
	}
	if (raw < 0) {
		raw = 0;
	}
	/* 3600000 uV / 4096 = 878.90625 uV/LSB */
	*uv_out = (int32_t)(((int64_t)raw * 3600000LL + 2048LL) / 4096LL);
	return 0;
}

static int saadc_read_interleaved_co_vdd(bool calibrate_first, int32_t *co_uv_out, int32_t *vdd_uv_out)
{
	int64_t sum_co = 0;
	int64_t sum_vdd = 0;

	for (int i = 0; i < SAADC_INTERLEAVE_N; i++) {
		int32_t u_vdd = 0, u_co = 0;
		int err;

		err = saadc_read_single_uv(&g_adc_vdd, (i == 0 && calibrate_first), &u_vdd);
		if (err != 0) {
			return err;
		}
		err = saadc_read_single_uv(&g_adc_co, false, &u_co);
		if (err != 0) {
			return err;
		}
		sum_vdd += u_vdd;
		sum_co += u_co;
	}

	*co_uv_out = (int32_t)(sum_co / SAADC_INTERLEAVE_N);
	*vdd_uv_out = (int32_t)(sum_vdd / SAADC_INTERLEAVE_N);
	return 0;
}

static int saadc_read_vbat_mv(uint16_t *vbat_mv_out)
{
	/* Enable switched 100k/100k divider via Q3->Q2 */
	gpio_pin_set_dt(&g_vbat_en, 1);
	/* C15 (100nF) + 50k Thevenin -> tau = 5 ms; wait 35 ms (7*tau) for <0.1% settling error */
	k_msleep(35);

	int64_t sum_uv = 0;
	int err = 0;

	for (int i = 0; i < SAADC_VBAT_AVG_N; i++) {
		int32_t u = 0;

		err = saadc_read_single_uv(&g_adc_vbat, false, &u);
		if (err != 0) {
			break;
		}
		sum_uv += u;
	}

	/* Immediately disable divider to eliminate quiescent drain */
	gpio_pin_set_dt(&g_vbat_en, 0);

	if (err != 0) {
		return err;
	}

	/* 1:1 divider -> VBAT = 2 * V_ADC */
	int32_t mv = (int32_t)(((sum_uv / SAADC_VBAT_AVG_N) * 2LL + 500LL) / 1000LL);

	if (mv < 0) {
		mv = 0;
	} else if (mv > 6000) {
		mv = 6000;
	}
	*vbat_mv_out = (uint16_t)mv;
	return 0;
}

int sensors_init(const struct co_cal_config *cfg)
{
	int err;

	if (!adc_is_ready_dt(&g_adc_co) ||
	    !adc_is_ready_dt(&g_adc_vdd) ||
	    !adc_is_ready_dt(&g_adc_vbat)) {
		LOG_ERR("SAADC not ready");
		return -ENODEV;
	}

	err = adc_channel_setup_dt(&g_adc_co);
	if (err != 0) {
		return err;
	}
	err = adc_channel_setup_dt(&g_adc_vdd);
	if (err != 0) {
		return err;
	}
	err = adc_channel_setup_dt(&g_adc_vbat);
	if (err != 0) {
		return err;
	}

	gpio_pin_configure_dt(&g_vbat_en, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&g_vbus_det, GPIO_INPUT);
	gpio_pin_configure_dt(&g_chg_stat, GPIO_INPUT);
	gpio_pin_configure_dt(&g_chg_stdby, GPIO_INPUT);

	g_gain_idx = (enum lmp_gain_idx)cfg->gain_idx;
	g_fet_short = false;
	g_afe_ok = (lmp91000_configure(g_i2c0, g_gain_idx, g_fet_short) == 0);
	g_last_saadc_cal_ms = 0;
	g_last_slow_ms = 0;
	g_last_vbat_ms = 0;
	g_last_verify_ms = k_uptime_get();
	g_last_sample_ms = 0;
	g_ema_init = false;
	g_sample_fresh = false;
	g_vbat_init = false;
	g_vbat_raw_low = false;

	return g_afe_ok ? 0 : -EIO;
}

int sensors_reconfigure_afe(enum lmp_gain_idx gain_idx, bool fet_short)
{
	g_sample_fresh = false;
	int err = lmp91000_configure(g_i2c0, gain_idx, fet_short);

	if (err == 0) {
		g_gain_idx = gain_idx;
		g_fet_short = fet_short;
		g_afe_ok = true;
		g_ema_init = false;
		g_last_verify_ms = k_uptime_get();
	} else {
		g_afe_ok = false;
	}
	return err;
}

void sensors_sample(const struct co_cal_config *cfg, bool force_slow,
		    struct co_telemetry *out)
{
	int64_t now_ms = k_uptime_get();
	uint8_t fault_mask = 0U;
	uint8_t flags = 0U;

	/* Charger & VBUS GPIOs */
	bool vbus = (gpio_pin_get_dt(&g_vbus_det) > 0);
	bool chg = (gpio_pin_get_dt(&g_chg_stat) > 0);
	bool full = (gpio_pin_get_dt(&g_chg_stdby) > 0);

	if (vbus) {
		flags |= FLAG_VBUS_PRESENT;
	}
	if (chg) {
		flags |= FLAG_CHARGING;
	}
	if (full) {
		flags |= FLAG_CHARGE_FULL;
	}
	if (cfg->cal_flags & 0x01U) {
		flags |= FLAG_CAL_ZERO_DONE;
	}
	if (cfg->cal_flags & 0x02U) {
		flags |= FLAG_CAL_SPAN_DONE;
	}
	if (cfg->aging_seconds >= CO_MON_AGING_TARGET_S) {
		flags |= FLAG_AGING_48H_DONE;
	}

	bool vbus_changed = (vbus != g_prev_vbus);

	g_prev_vbus = vbus;

	/* VBAT sampling: prefer zero-load resting OCV (OLED off) every 60 s; 10 s on USB;
	 * skip sampling during brief OLED wake (<120 s) so 20 mA display sag doesn't jitter SoC. */
	bool oled_on = oled_ui_is_awake();
	int64_t vbat_interval = vbus ? VBAT_CHG_INTERVAL_MS
				     : (oled_on ? VBAT_AWAKE_FALLBACK_MS : VBAT_REST_INTERVAL_MS);
	if (force_slow || vbus_changed || !g_vbat_init ||
	    (now_ms - g_last_vbat_ms) >= vbat_interval) {
		uint16_t vbat = 0;

		if (saadc_read_vbat_mv(&vbat) == 0) {
			g_last_vbat_ms = now_ms;
			if (!g_vbat_init || force_slow || vbus_changed) {
				g_vbat_ema_mv = (float)vbat;
				g_vbat_init = true;
			} else {
				g_vbat_ema_mv += VBAT_EMA_ALPHA * ((float)vbat - g_vbat_ema_mv);
			}
			int32_t filt_mv = (int32_t)lroundf(g_vbat_ema_mv);
			if (filt_mv < 0) {
				filt_mv = 0;
			} else if (filt_mv > 6000) {
				filt_mv = 6000;
			}
			g_cached_vbat_mv = (uint16_t)filt_mv;
			g_vbat_raw_low = (vbat < 3200U);
		} else {
			fault_mask |= FAULT_ADC;
		}
	}

	/* SHT40 every 10 s (or forced / VBUS change), isolated so it never blocks CO AFE */
	if (force_slow || vbus_changed || g_last_slow_ms == 0 || (now_ms - g_last_slow_ms) >= 10000LL) {
		g_last_slow_ms = now_ms;

		int16_t t = 0;
		uint16_t rh = 0;

		if (sht40_read(g_i2c0, &t, &rh) == 0) {
			g_cached_temp_x100 = t;
			g_cached_rh_x100 = rh;
			g_sht_ok = true;
		} else {
			g_sht_ok = false;
			g_cached_temp_x100 = TEMP_C_X100_INVALID;
			g_cached_rh_x100 = RH_X100_INVALID;
		}
	}

	if (!g_sht_ok) {
		fault_mask |= FAULT_SHT40;
	} else if (vbus && (g_cached_temp_x100 < CHG_TEMP_MIN_X100 || g_cached_temp_x100 > CHG_TEMP_MAX_X100)) {
		/* Advisory warning: ambient outside safe 10..35 C LiPo charging window */
		flags |= FLAG_CHG_TEMP_WARN;
	}

	if (g_cached_vbat_mv < 3300U || g_vbat_raw_low) {
		fault_mask |= FAULT_VBAT_LOW;
	}

	/* Periodic LMP91000 health verification (every 30 s or retry if previously faulted) */
	if (!g_afe_ok || (now_ms - g_last_verify_ms) >= 30000LL) {
		g_last_verify_ms = now_ms;
		int verr = lmp91000_verify(g_i2c0, g_gain_idx, g_fet_short);

		if (verr != 0) {
			/* Attempt single clean re-configure in case of transient brownout */
			verr = lmp91000_configure(g_i2c0, g_gain_idx, g_fet_short);
		}
		if (verr != 0) {
			g_afe_ok = false;
			fault_mask |= (verr == -EIO) ? FAULT_LMP_READBACK : FAULT_LMP_I2C;
		} else {
			g_afe_ok = true;
		}
	}

	/* Trigger SAADC offset calibration on startup, every 10 min, or >5 C temp shift */
	bool need_cal = (g_last_saadc_cal_ms == 0) ||
			((now_ms - g_last_saadc_cal_ms) >= SAADC_RECAL_INTERVAL_MS);
	if (!need_cal && g_sht_ok && g_last_cal_temp_x100 != TEMP_C_X100_INVALID) {
		int32_t dt_temp = (int32_t)g_cached_temp_x100 - (int32_t)g_last_cal_temp_x100;
		if (dt_temp >= 500 || dt_temp <= -500) {
			need_cal = true;
		}
	}

	int32_t co_uv = 0, vdd_uv = 0;
	int adc_err = saadc_read_interleaved_co_vdd(need_cal, &co_uv, &vdd_uv);

	if (adc_err != 0) {
		fault_mask |= FAULT_ADC;
	} else {
		if (need_cal) {
			g_last_saadc_cal_ms = now_ms;
			g_last_cal_temp_x100 = g_cached_temp_x100;
		}
		g_last_co_uv = co_uv;
		g_last_vdd_uv = vdd_uv;
	}

	uint16_t co_mv = (uint16_t)((co_uv + 500) / 1000);
	uint16_t vdd_mv = (uint16_t)((vdd_uv + 500) / 1000);

	/* Determine explicit measurement state & CO concentration */
	enum co_meas_state mstate = MEAS_STATE_VALID;
	int16_t raw_ppm_x10 = CO_PPM_X10_INVALID;
	int16_t filt_ppm_x10 = CO_PPM_X10_INVALID;

	if (!g_afe_ok || adc_err != 0 || vdd_mv < AFE_VDD_MIN_MV || vdd_mv > AFE_VDD_MAX_MV) {
		mstate = MEAS_STATE_AFE_FAULT;
		if (!g_afe_ok && !(fault_mask & (FAULT_LMP_I2C | FAULT_LMP_READBACK))) {
			fault_mask |= FAULT_LMP_READBACK;
		}
		g_ema_init = false;
		g_sample_fresh = false;
	} else if (g_fet_short) {
		/* Explicit storage mode (WE shorted to RE): monitoring disabled */
		mstate = MEAS_STATE_STORAGE;
		g_ema_init = false;
		g_sample_fresh = false;
	} else if (co_mv < CO_VOUT_MIN_MV) {
		fault_mask |= FAULT_VOUT_LOW;
		mstate = MEAS_STATE_SENSOR_FAULT;
		g_ema_init = false;
		g_sample_fresh = false;
	} else if (co_mv > CO_VOUT_OVERRANGE_MV) {
		fault_mask |= FAULT_VOUT_HIGH;
		mstate = MEAS_STATE_OVER_RANGE;
		raw_ppm_x10 = CO_PPM_X10_OVERRANGE;
		filt_ppm_x10 = CO_PPM_X10_OVERRANGE;
		g_sample_fresh = false;
	} else {
		g_sample_fresh = true;
		/* Ratiometric zero referenced directly to live AFE_VDD.
		 * Enforce nominal Winsen ME2-CO span whenever bit 1 (span gas cal) is clear,
		 * so cleared/zero-only NVS records never retain a stale gas-calibrated slope. */
		uint16_t eff_span = ((cfg->cal_flags & 0x02U) != 0U)
			? cfg->span_uv_per_ppm_x10
			: lmp91000_default_span_uv_per_ppm_x10((enum lmp_gain_idx)cfg->gain_idx);
		int64_t v_zero_uv = ((int64_t)vdd_uv * (int64_t)cfg->zero_ratio_x10000 + 5000LL) / 10000LL;
		int64_t delta_uv = (int64_t)co_uv - v_zero_uv;
		int64_t ppm_x10_i64 = (delta_uv * 100LL) / (int64_t)eff_span;

		/* Allow slight negative display down to -5.0 ppm for baseline drift diagnostics */
		if (ppm_x10_i64 < -50LL) {
			ppm_x10_i64 = -50LL;
		} else if (ppm_x10_i64 > 20000LL) {
			ppm_x10_i64 = 20000LL;
		}
		raw_ppm_x10 = (int16_t)ppm_x10_i64;

		/* Monotonic dt-based EMA filter (independent of sampling cadence) */
		float dt_s = (g_last_sample_ms > 0) ? ((float)(now_ms - g_last_sample_ms) / 1000.0f) : 2.0f;
		if (dt_s < 0.05f) {
			dt_s = 0.05f;
		} else if (dt_s > 30.0f) {
			dt_s = 30.0f;
		}
		if (!g_ema_init) {
			g_co_ema_ppm_x10 = (float)raw_ppm_x10;
			g_ema_init = true;
		} else {
			float alpha = 1.0f - expf(-dt_s / CO_EMA_TAU_S);
			g_co_ema_ppm_x10 += alpha * ((float)raw_ppm_x10 - g_co_ema_ppm_x10);
		}
		int32_t rounded = (int32_t)lroundf(g_co_ema_ppm_x10);
		if (rounded < 0) {
			rounded = 0; /* Clamp sub-zero noise to 0.0 for display/alarm */
		} else if (rounded > 20000) {
			rounded = 20000;
		}
		filt_ppm_x10 = (int16_t)rounded;

		if (cfg->aging_seconds < CO_MON_AGING_TARGET_S) {
			mstate = MEAS_STATE_CONDITIONING;
		} else if ((cfg->cal_flags & 0x01U) == 0U) {
			/* Fresh-air zero cal (bit 0) unlocks valid PPM using nominal Winsen ME2-CO span;
			 * optional span-gas cal (bit 1) remains supported anytime via BLE CMD_CAL_SPAN. */
			mstate = MEAS_STATE_UNCALIBRATED;
		} else {
			mstate = MEAS_STATE_VALID;
		}
	}

	g_last_sample_ms = now_ms;

	out->uptime_s = (uint32_t)(now_ms / 1000LL);
	out->co_ppm_x10 = filt_ppm_x10;
	out->co_raw_ppm_x10 = raw_ppm_x10;
	out->temp_c_x100 = g_cached_temp_x100;
	out->rh_x100 = g_cached_rh_x100;
	out->vbat_mv = g_cached_vbat_mv;
	out->co_vout_mv = co_mv;
	out->afe_vdd_mv = vdd_mv;
	out->meas_state = (uint8_t)mstate;
	out->flags = flags;
	out->fault_mask = fault_mask;
	out->gain_idx = (uint8_t)g_gain_idx;
	out->storage_fet_short = g_fet_short;
}

void sensors_reset_filter(void)
{
	g_ema_init = false;
	g_co_ema_ppm_x10 = 0.0f;
}

int sensors_capture_zero_ratio(uint16_t *zero_ratio_x10000_out)
{
	if (!g_sample_fresh || !g_afe_ok || g_fet_short || g_last_vdd_uv < 2700000) {
		return -EIO;
	}
	int64_t ratio = ((int64_t)g_last_co_uv * 10000LL + (g_last_vdd_uv / 2)) / (int64_t)g_last_vdd_uv;

	/* Tight clean-air zero window near 20% INT_Z (17.5% .. 22.0%) so hazardous CO cannot be zeroed out */
	if (ratio < 1750LL || ratio > 2200LL) {
		return -ERANGE;
	}
	*zero_ratio_x10000_out = (uint16_t)ratio;
	return 0;
}

int sensors_capture_span(const struct co_cal_config *cfg, uint16_t ref_ppm_x10,
			 uint16_t *span_uv_per_ppm_x10_out)
{
	if (!g_sample_fresh || !g_afe_ok || g_fet_short || g_last_vdd_uv < 2700000) {
		return -EIO;
	}
	/* Require reference gas in 20.0 .. 1000.0 ppm */
	if (ref_ppm_x10 < 200U || ref_ppm_x10 > 10000U) {
		return -EINVAL;
	}

	int64_t v_zero_uv = ((int64_t)g_last_vdd_uv * (int64_t)cfg->zero_ratio_x10000 + 5000LL) / 10000LL;
	int64_t delta_uv = (int64_t)g_last_co_uv - v_zero_uv;

	/* Must have clear positive response above zero */
	if (delta_uv < 2000LL) {
		return -ERANGE;
	}

	/* span in 0.1 uV/ppm = (delta_uv * 100) / ref_ppm_x10 */
	int64_t span = (delta_uv * 100LL + (ref_ppm_x10 / 2)) / (int64_t)ref_ppm_x10;

	if (span < 100LL || span > 50000LL) {
		return -ERANGE;
	}
	*span_uv_per_ppm_x10_out = (uint16_t)span;
	return 0;
}

uint8_t sensors_run_electronic_check(enum lmp_gain_idx gain_idx, bool fet_short)
{
	uint8_t err_mask = 0U;

	if (lmp91000_verify(g_i2c0, gain_idx, fet_short) != 0) {
		err_mask |= FAULT_LMP_READBACK;
	}

	int16_t t = 0;
	uint16_t rh = 0;

	if (sht40_read(g_i2c0, &t, &rh) != 0) {
		err_mask |= FAULT_SHT40;
	}

	uint16_t vbat = 0;

	if (saadc_read_vbat_mv(&vbat) != 0) {
		err_mask |= FAULT_ADC;
	} else if (vbat < 3300U) {
		err_mask |= FAULT_VBAT_LOW;
	}

	return err_mask;
}
