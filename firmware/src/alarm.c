#include "alarm.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(alarm, LOG_LEVEL_INF);

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec g_buz_en1 = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, buz_en1_gpios);
static const struct gpio_dt_spec g_buz_en2 = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, buz_en2_gpios);
static const struct gpio_dt_spec g_led_r   = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, led_r_gpios);
static const struct gpio_dt_spec g_led_g   = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, led_g_gpios);
static const struct gpio_dt_spec g_led_b   = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, led_b_gpios);
static const struct pwm_dt_spec  g_buz_pwm = PWM_DT_SPEC_GET(ZEPHYR_USER_NODE);

#define BUZ_PERIOD_NS           PWM_HZ(4000) /* 4.0 kHz Murata PKLCS1212E4001 */
#define HUSH_DURATION_MS        (5 * 60 * 1000LL)
#define HUSH_MAX_CO_PPM_X10     2000 /* Cannot hush or auto-cancels >= 200.0 ppm */

#define BOOST_3X_ENTER_MV       3450U
#define BOOST_3X_EXIT_MV        3600U
#define BOOST_3X_HARD_MAX_MV    4300U

#define FAST_CO_PPM_X10         4000 /* >= 400 ppm for >= 3 s -> immediate ALARM */
#define MED_CO_PPM_X10          1500 /* >= 150 ppm for >= 15 s -> ALARM */
#define HYST_PPM_X10            50   /* 5.0 ppm release hysteresis */

static K_MUTEX_DEFINE(g_alarm_mutex);

static bool g_pwm_ready;
static enum co_alarm_state g_state = ALARM_STATE_OK;
static bool g_boost_3x;
static uint16_t g_last_vbat_mv = 3700U;
static bool g_last_vbus;
static bool g_last_ble_conn;
static uint8_t g_last_flags;
static uint8_t g_last_meas_state;
static int16_t g_last_co_ppm_x10 = CO_PPM_X10_INVALID;
static int16_t g_last_raw_ppm_x10 = CO_PPM_X10_INVALID;

static int64_t g_prewarn_since_ms;
static int64_t g_alarm_low_since_ms;
static int64_t g_alarm_med_since_ms;
static int64_t g_alarm_fast_since_ms;
static int64_t g_hush_until_ms;
static bool g_remote_hush_used;
static int64_t g_last_heartbeat_ms;

static uint8_t g_t4_step;
static bool g_selftest_active;

static struct k_work_delayable g_pattern_work;

static void led_set_rgb(bool r, bool g, bool b)
{
	gpio_pin_set_dt(&g_led_r, r ? 1 : 0);
	gpio_pin_set_dt(&g_led_g, g ? 1 : 0);
	gpio_pin_set_dt(&g_led_b, b ? 1 : 0);
}

static void piezo_update_boost_mode(uint16_t vbat_mv, bool vbus_present)
{
	if (vbus_present || vbat_mv > BOOST_3X_HARD_MAX_MV) {
		g_boost_3x = false;
		return;
	}
	if (!g_boost_3x && vbat_mv <= BOOST_3X_ENTER_MV) {
		g_boost_3x = true;
	} else if (g_boost_3x && vbat_mv >= BOOST_3X_EXIT_MV) {
		g_boost_3x = false;
	}
}

static void piezo_set(bool on)
{
	if (!on || !g_pwm_ready) {
		if (g_pwm_ready) {
			(void)pwm_set_dt(&g_buz_pwm, BUZ_PERIOD_NS, 0U);
		}
		gpio_pin_set_dt(&g_buz_en1, 0);
		gpio_pin_set_dt(&g_buz_en2, 0);
		return;
	}

	piezo_update_boost_mode(g_last_vbat_mv, g_last_vbus);
	gpio_pin_set_dt(&g_buz_en1, 1);
	gpio_pin_set_dt(&g_buz_en2, g_boost_3x ? 1 : 0);
	(void)pwm_set_dt(&g_buz_pwm, BUZ_PERIOD_NS, BUZ_PERIOD_NS / 2U);
}

static void pattern_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);

	/* Real CO alarm has unconditional priority over self-test */
	if (g_selftest_active && g_state != ALARM_STATE_ALARM) {
		k_mutex_unlock(&g_alarm_mutex);
		k_work_reschedule(&g_pattern_work, K_MSEC(100));
		return;
	}

	int64_t now = k_uptime_get();
	uint32_t next_ms = 1000U;
	bool do_hb_pulse = false;
	bool hb_blue = false;

	switch (g_state) {
	case ALARM_STATE_ALARM: {
		bool pulse_on = (g_t4_step < 7U) && ((g_t4_step & 1U) == 0U);
		piezo_set(pulse_on);
		led_set_rgb(pulse_on, false, false);
		next_ms = (g_t4_step == 7U) ? 1200U : 100U;
		g_t4_step = (uint8_t)((g_t4_step + 1U) & 7U);
		break;
	}
	case ALARM_STATE_HUSHED:
		piezo_set(false);
		led_set_rgb((g_t4_step & 1U) == 0U, false, false);
		g_t4_step++;
		next_ms = (g_t4_step & 1U) ? 80U : 920U;
		break;

	case ALARM_STATE_PREWARN:
		if (g_t4_step == 0U) {
			piezo_set(true);
			led_set_rgb(true, true, false);
			g_t4_step = 1U;
			next_ms = 60U;
		} else if (g_t4_step == 1U) {
			piezo_set(false);
			led_set_rgb(false, false, false);
			g_t4_step = 2U;
			next_ms = 120U;
		} else if (g_t4_step == 2U) {
			piezo_set(true);
			led_set_rgb(true, true, false);
			g_t4_step = 3U;
			next_ms = 60U;
		} else {
			piezo_set(false);
			bool flash = ((g_t4_step % 2U) == 0U);
			led_set_rgb(flash, flash, false);
			g_t4_step++;
			if (g_t4_step >= 32U) {
				g_t4_step = 0U;
			}
			next_ms = flash ? 60U : 1940U;
		}
		break;

	case ALARM_STATE_FAULT:
		if (g_t4_step == 0U) {
			piezo_set(true);
			led_set_rgb(true, false, false);
			g_t4_step = 1U;
			next_ms = 50U;
		} else {
			piezo_set(false);
			bool phase = ((g_t4_step & 1U) == 0U);
			if ((g_t4_step % 4U) == 2U) {
				led_set_rgb(true, true, false);
			} else if (phase) {
				led_set_rgb(true, false, false);
			} else {
				led_set_rgb(false, false, false);
			}
			g_t4_step++;
			if (g_t4_step >= 60U) {
				g_t4_step = 0U;
			}
			next_ms = phase ? 70U : 1930U;
		}
		break;

	case ALARM_STATE_DISABLED: {
		/* Distinct monitoring-disabled (storage FET) amber indicator */
		piezo_set(false);
		bool on = ((g_t4_step & 1U) == 0U);
		led_set_rgb(on, on, false);
		g_t4_step++;
		next_ms = on ? 60U : 2940U;
		break;
	}

	case ALARM_STATE_OK:
	default:
		piezo_set(false);
		if (g_last_flags & FLAG_CFG_ARMED) {
			bool on = ((g_t4_step & 1U) == 0U);
			led_set_rgb(false, on, on);
			g_t4_step++;
			next_ms = on ? 40U : 460U;
		} else if (g_last_flags & FLAG_VBUS_PRESENT) {
			bool on = ((g_t4_step & 1U) == 0U);
			if (g_last_flags & FLAG_CHG_TEMP_WARN) {
				led_set_rgb(on, on, false);
			} else if (g_last_flags & FLAG_CHARGE_FULL) {
				led_set_rgb(false, on, false);
			} else {
				led_set_rgb(false, false, on);
			}
			g_t4_step++;
			next_ms = on ? 50U : 1950U;
		} else if ((now - g_last_heartbeat_ms) >= 15000LL) {
			g_last_heartbeat_ms = now;
			do_hb_pulse = true;
			hb_blue = g_last_ble_conn;
			next_ms = 1000U;
		} else {
			led_set_rgb(false, false, false);
			next_ms = 1000U;
		}
		break;
	}

	if (do_hb_pulse) {
		led_set_rgb(false, !hb_blue, hb_blue);
	}
	k_mutex_unlock(&g_alarm_mutex);

	if (do_hb_pulse) {
		k_msleep(15);
		k_mutex_lock(&g_alarm_mutex, K_FOREVER);
		if (g_state == ALARM_STATE_OK && !(g_last_flags & (FLAG_CFG_ARMED | FLAG_VBUS_PRESENT))) {
			led_set_rgb(false, false, false);
		}
		k_mutex_unlock(&g_alarm_mutex);
	}

	k_work_reschedule(&g_pattern_work, K_MSEC(next_ms));
}

int alarm_init(void)
{
	/* Always initialize pattern work first so scheduling can never crash even if PWM fails (P1-9) */
	k_work_init_delayable(&g_pattern_work, pattern_work_handler);

	gpio_pin_configure_dt(&g_buz_en1, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&g_buz_en2, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&g_led_r, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&g_led_g, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&g_led_b, GPIO_OUTPUT_INACTIVE);
	led_set_rgb(false, false, false);

	g_pwm_ready = device_is_ready(g_buz_pwm.dev);
	if (!g_pwm_ready) {
		LOG_ERR("PWM0 device not ready — audible alarm unavailable");
		k_work_reschedule(&g_pattern_work, K_MSEC(500));
		return -ENODEV;
	}

	piezo_set(false);
	k_work_reschedule(&g_pattern_work, K_MSEC(500));
	return 0;
}

static void update_timer(bool cond_enter, bool cond_clear, int64_t now_ms, int64_t *since_ms)
{
	if (cond_enter) {
		if (*since_ms == 0) {
			*since_ms = now_ms;
		}
	} else if (cond_clear) {
		*since_ms = 0;
	}
}

bool alarm_update(const struct co_cal_config *cfg, struct co_telemetry *tel, bool ble_connected)
{
	int64_t now = k_uptime_get();
	bool changed = false;

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);

	enum co_alarm_state prev = g_state;
	enum co_alarm_state next = ALARM_STATE_OK;

	g_last_vbat_mv = tel->vbat_mv;
	g_last_vbus = (tel->flags & FLAG_VBUS_PRESENT) != 0U;
	g_last_ble_conn = ble_connected;
	g_last_flags = tel->flags;
	g_last_meas_state = tel->meas_state;
	g_last_co_ppm_x10 = tel->co_ppm_x10;
	g_last_raw_ppm_x10 = tel->co_raw_ppm_x10;

	if (tel->meas_state == MEAS_STATE_OVER_RANGE) {
		/* Preserve an active/hushed alarm immediately on overrange; never downgrade to PREWARN (P1-7) */
		update_timer(true, false, now, &g_alarm_fast_since_ms);
		g_hush_until_ms = 0;
		if (prev == ALARM_STATE_ALARM || prev == ALARM_STATE_HUSHED ||
		    (now - g_alarm_fast_since_ms) >= 3000LL) {
			next = ALARM_STATE_ALARM;
		} else {
			next = ALARM_STATE_PREWARN;
		}
	} else if (tel->meas_state == MEAS_STATE_AFE_FAULT ||
		   tel->meas_state == MEAS_STATE_SENSOR_FAULT) {
		g_prewarn_since_ms = 0;
		g_alarm_low_since_ms = 0;
		g_alarm_med_since_ms = 0;
		g_alarm_fast_since_ms = 0;
		g_hush_until_ms = 0;
		next = ALARM_STATE_FAULT;
	} else if (tel->meas_state == MEAS_STATE_STORAGE || tel->storage_fet_short) {
		g_prewarn_since_ms = 0;
		g_alarm_low_since_ms = 0;
		g_alarm_med_since_ms = 0;
		g_alarm_fast_since_ms = 0;
		g_hush_until_ms = 0;
		next = ALARM_STATE_DISABLED;
	} else if (tel->co_ppm_x10 == CO_PPM_X10_INVALID) {
		g_prewarn_since_ms = 0;
		g_alarm_low_since_ms = 0;
		g_alarm_med_since_ms = 0;
		g_alarm_fast_since_ms = 0;
		next = ALARM_STATE_OK;
	} else {
		int16_t pre_thr = (int16_t)(cfg->prewarn_ppm * 10U);
		int16_t alm_thr = (int16_t)(cfg->alarm_ppm * 10U);
		int16_t raw = (tel->co_raw_ppm_x10 != CO_PPM_X10_INVALID) ? tel->co_raw_ppm_x10 : tel->co_ppm_x10;

		update_timer(raw >= FAST_CO_PPM_X10, raw < (FAST_CO_PPM_X10 - HYST_PPM_X10), now, &g_alarm_fast_since_ms);
		update_timer(tel->co_ppm_x10 >= MED_CO_PPM_X10, tel->co_ppm_x10 < (MED_CO_PPM_X10 - HYST_PPM_X10), now, &g_alarm_med_since_ms);
		update_timer(tel->co_ppm_x10 >= alm_thr, tel->co_ppm_x10 < (alm_thr - HYST_PPM_X10), now, &g_alarm_low_since_ms);
		update_timer(tel->co_ppm_x10 >= pre_thr, tel->co_ppm_x10 < (pre_thr - HYST_PPM_X10), now, &g_prewarn_since_ms);

		bool trig_alarm =
			(g_alarm_fast_since_ms > 0 && (now - g_alarm_fast_since_ms) >= 3000LL) ||
			(g_alarm_med_since_ms  > 0 && (now - g_alarm_med_since_ms)  >= 15000LL) ||
			(g_alarm_low_since_ms  > 0 && (now - g_alarm_low_since_ms)  >= 60000LL);
		bool trig_pre = (g_prewarn_since_ms > 0 && (now - g_prewarn_since_ms) >= 60000LL);

		if (trig_alarm) {
			if (tel->co_ppm_x10 >= HUSH_MAX_CO_PPM_X10 || raw >= HUSH_MAX_CO_PPM_X10) {
				g_hush_until_ms = 0;
			}
			if (g_hush_until_ms > now) {
				next = ALARM_STATE_HUSHED;
			} else {
				g_hush_until_ms = 0;
				next = ALARM_STATE_ALARM;
			}
		} else {
			g_hush_until_ms = 0;
			g_remote_hush_used = false;
			next = trig_pre ? ALARM_STATE_PREWARN : ALARM_STATE_OK;
		}
	}

	g_state = next;
	tel->alarm_state = (uint8_t)next;
	if (next != prev) {
		g_t4_step = 0U;
		changed = true;
	}

	k_mutex_unlock(&g_alarm_mutex);

	if (changed) {
		LOG_INF("Alarm state transition: %u -> %u (CO=%d/10 ppm)",
			(unsigned)prev, (unsigned)next, tel->co_ppm_x10);
		k_work_reschedule(&g_pattern_work, K_NO_WAIT);
	}
	return changed;
}

bool alarm_request_hush(bool from_remote)
{
	k_mutex_lock(&g_alarm_mutex, K_FOREVER);

	if (g_state != ALARM_STATE_ALARM || g_last_meas_state == MEAS_STATE_OVER_RANGE) {
		k_mutex_unlock(&g_alarm_mutex);
		return false;
	}
	/* Check BOTH filtered and raw CO against 200 ppm hush ceiling (P1-7) */
	if (g_last_co_ppm_x10 == CO_PPM_X10_OVERRANGE ||
	    g_last_co_ppm_x10 >= HUSH_MAX_CO_PPM_X10 ||
	    (g_last_raw_ppm_x10 != CO_PPM_X10_INVALID && g_last_raw_ppm_x10 >= HUSH_MAX_CO_PPM_X10)) {
		k_mutex_unlock(&g_alarm_mutex);
		return false;
	}
	if (from_remote && g_remote_hush_used) {
		k_mutex_unlock(&g_alarm_mutex);
		return false;
	}
	if (from_remote) {
		g_remote_hush_used = true;
	}
	g_hush_until_ms = k_uptime_get() + HUSH_DURATION_MS;
	g_state = ALARM_STATE_HUSHED;
	g_t4_step = 0U;
	piezo_set(false);

	k_mutex_unlock(&g_alarm_mutex);

	k_work_reschedule(&g_pattern_work, K_NO_WAIT);
	LOG_INF("Alarm hushed for 5 min (remote=%d)", from_remote ? 1 : 0);
	return true;
}

bool alarm_play_selftest(uint16_t vbat_mv, bool vbus_present)
{
	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	/* Never interrupt an active CO alarm or pre-warning (P0-2) */
	if (g_state == ALARM_STATE_ALARM || g_state == ALARM_STATE_PREWARN || g_state == ALARM_STATE_HUSHED) {
		k_mutex_unlock(&g_alarm_mutex);
		return false;
	}
	g_selftest_active = true;
	g_last_vbat_mv = vbat_mv;
	g_last_vbus = vbus_present;
	k_mutex_unlock(&g_alarm_mutex);

	led_set_rgb(true, false, false);
	k_msleep(140);
	led_set_rgb(false, true, false);
	k_msleep(140);
	led_set_rgb(false, false, true);
	k_msleep(140);
	led_set_rgb(false, false, false);

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	if (g_state != ALARM_STATE_ALARM) {
		piezo_set(true);
	}
	k_mutex_unlock(&g_alarm_mutex);
	k_msleep(90);

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	if (g_state != ALARM_STATE_ALARM) {
		piezo_set(false);
	}
	k_mutex_unlock(&g_alarm_mutex);
	k_msleep(90);

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	if (g_state != ALARM_STATE_ALARM) {
		piezo_set(true);
	}
	k_mutex_unlock(&g_alarm_mutex);
	k_msleep(90);

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	if (g_state != ALARM_STATE_ALARM) {
		piezo_set(false);
	}
	g_selftest_active = false;
	k_mutex_unlock(&g_alarm_mutex);

	k_work_reschedule(&g_pattern_work, K_MSEC(50));
	return true;
}

void alarm_beep_short(uint16_t vbat_mv, bool vbus_present, uint32_t duration_ms)
{
	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	if (g_state == ALARM_STATE_ALARM) {
		k_mutex_unlock(&g_alarm_mutex);
		return;
	}
	g_selftest_active = true;
	g_last_vbat_mv = vbat_mv;
	g_last_vbus = vbus_present;
	piezo_set(true);
	k_mutex_unlock(&g_alarm_mutex);

	k_msleep(duration_ms);

	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	if (g_state != ALARM_STATE_ALARM) {
		piezo_set(false);
	}
	g_selftest_active = false;
	k_mutex_unlock(&g_alarm_mutex);
}

enum co_alarm_state alarm_get_state(void)
{
	k_mutex_lock(&g_alarm_mutex, K_FOREVER);
	enum co_alarm_state s = g_state;
	k_mutex_unlock(&g_alarm_mutex);
	return s;
}
