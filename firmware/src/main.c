/*
 * Portable Camping CO Auxiliary Monitor & Data Logger — Rev.C1 Firmware
 * MCU: nRF52840 (EBYTE E73-2G4M08S1C) | SDK: Nordic nRF Connect SDK v3.4.3
 *
 * Single-owner architecture: main() exclusively owns I2C0, SAADC, AFE state,
 * NVS/Flash writes, alarm transitions, and OLED refresh. BLE GATT control
 * writes enqueue into g_ctrl_msgq for serialized execution.
 *
 * SAFETY NOTICE: Auxiliary monitor & logger ONLY (NOT UL 2034 / EN 50291 certified).
 */

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "alarm.h"
#include "app_types.h"
#include "ble_svc.h"
#include "lmp91000.h"
#include "oled_ui.h"
#include "sensors.h"
#include "storage.h"

LOG_MODULE_REGISTER(co_monitor, LOG_LEVEL_INF);

#define ZEPHYR_USER_NODE        DT_PATH(zephyr_user)
#define SAMPLE_FAST_MS          1000U
#define SAMPLE_SLOW_MS          2000U
#define LOG_INTERVAL_MS         60000LL
#define AGING_SAVE_INTERVAL_S   1800UL
#define CFG_ARM_WINDOW_MS       30000LL
#define WDT_TIMEOUT_MS          10000U

static const struct gpio_dt_spec g_btn = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, btn_wake_gpios);
static struct gpio_callback g_btn_cb;

static struct co_cal_config g_cfg;
static struct co_telemetry g_tel;

static int64_t g_arm_until_ms;
static int64_t g_unix_offset_s;
static bool g_wall_synced;
static bool g_clear_notify_pending;

/* Serialized BLE control queue -> main loop (P0-6) */
K_MSGQ_DEFINE(g_ctrl_msgq, sizeof(struct ble_ctrl_req), 4, 4);

static K_SEM_DEFINE(g_wake_sem, 0, 1);

static atomic_t g_btn_event_flags;
#define BTN_EVT_SHORT   BIT(0)
#define BTN_EVT_DOUBLE  BIT(1)
#define BTN_EVT_LONG    BIT(2)

/* Worker-owned button state machine (zero ISR-shared 64-bit timestamps, P0-7) */
static bool g_btn_down;
static int64_t g_btn_down_ms;
static bool g_btn_long_fired;
static bool g_btn_awaiting_second;
static int64_t g_btn_first_release_ms;
static struct k_work_delayable g_btn_poll_work;
static struct k_work_delayable g_btn_short_commit_work;

static void btn_short_commit_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (g_btn_awaiting_second) {
		g_btn_awaiting_second = false;
		atomic_or(&g_btn_event_flags, BTN_EVT_SHORT);
		k_sem_give(&g_wake_sem);
	}
}

static void btn_poll_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	bool pressed = (gpio_pin_get_dt(&g_btn) > 0);
	int64_t now = k_uptime_get();

	if (pressed) {
		if (!g_btn_down) {
			g_btn_down = true;
			g_btn_down_ms = now;
			g_btn_long_fired = false;
		}
		if (!g_btn_long_fired && (now - g_btn_down_ms) >= 3000LL) {
			g_btn_long_fired = true;
			g_btn_awaiting_second = false;
			k_work_cancel_delayable(&g_btn_short_commit_work);
			atomic_or(&g_btn_event_flags, BTN_EVT_LONG);
			k_sem_give(&g_wake_sem);
		} else if (!g_btn_long_fired) {
			k_work_reschedule(&g_btn_poll_work, K_MSEC(50));
		}
	} else if (g_btn_down) {
		int64_t held = now - g_btn_down_ms;
		g_btn_down = false;

		if (!g_btn_long_fired && held >= 30LL) {
			if (g_btn_awaiting_second && (now - g_btn_first_release_ms) <= 450LL) {
				g_btn_awaiting_second = false;
				k_work_cancel_delayable(&g_btn_short_commit_work);
				atomic_or(&g_btn_event_flags, BTN_EVT_DOUBLE);
				k_sem_give(&g_wake_sem);
			} else {
				g_btn_awaiting_second = true;
				g_btn_first_release_ms = now;
				k_work_reschedule(&g_btn_short_commit_work, K_MSEC(450));
			}
		}
	}
}

static void btn_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	/* ISR only nudges the worker — zero shared mutable state */
	k_work_reschedule(&g_btn_poll_work, K_MSEC(20));
}

static int enqueue_ble_ctrl(const struct ble_ctrl_req *req)
{
	int err = k_msgq_put(&g_ctrl_msgq, req, K_NO_WAIT);

	if (err == 0) {
		k_sem_give(&g_wake_sem);
	}
	return err;
}

static bool is_cfg_armed(void)
{
	return k_uptime_get() < g_arm_until_ms;
}

static bool is_hazardous_state(void)
{
	enum co_alarm_state a = alarm_get_state();

	return (a == ALARM_STATE_ALARM || a == ALARM_STATE_PREWARN || a == ALARM_STATE_HUSHED ||
		g_tel.meas_state == MEAS_STATE_OVER_RANGE);
}

static uint8_t execute_ble_ctrl_in_main(const struct ble_ctrl_req *req, uint16_t *detail_out)
{
	*detail_out = 0U;

	switch (req->cmd) {
	case CMD_SELF_TEST: {
		if (is_hazardous_state()) {
			return CTRL_ERR_REJECTED; /* Never interrupt active CO alarm (P0-2) */
		}
		uint8_t err_mask = sensors_run_electronic_check((enum lmp_gain_idx)g_cfg.gain_idx,
								g_tel.storage_fet_short);
		if (!alarm_play_selftest(g_tel.vbat_mv, (g_tel.flags & FLAG_VBUS_PRESENT) != 0U)) {
			return CTRL_ERR_REJECTED;
		}
		oled_ui_show_selftest(err_mask);
		*detail_out = err_mask;
		return (err_mask == 0U) ? CTRL_OK : CTRL_ERR_FAULT;
	}

	case CMD_HUSH:
		/* Require physical ARM window for remote hush (local SW1 press still works directly, P0-2) */
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		return alarm_request_hush(true) ? CTRL_OK : CTRL_ERR_REJECTED;

	case CMD_SET_TIME: {
		if (req->arg_len < 4U) {
			return CTRL_ERR_BAD_ARG;
		}
		uint32_t unix_s = sys_get_le32(req->args);
		if (unix_s < 1700000000UL) {
			return CTRL_ERR_BAD_ARG;
		}
		g_unix_offset_s = (int64_t)unix_s - (k_uptime_get() / 1000LL);
		g_wall_synced = true;
		LOG_INF("Wall clock synced: unix=%u", unix_s);
		return CTRL_OK;
	}

	case CMD_SYNC_LOGS: {
		if (storage_log_clear_is_busy()) {
			return CTRL_ERR_BUSY;
		}
		uint32_t from_seq = (req->arg_len >= 4U) ? sys_get_le32(req->args) : 1U;
		return (ble_svc_start_log_sync(from_seq) == 0) ? CTRL_OK : CTRL_ERR_FAULT;
	}

	case CMD_SYNC_STOP:
		ble_svc_stop_log_sync();
		return CTRL_OK;

	/* --- Safety-critical commands REQUIRE physical button ARM window --- */
	case CMD_CAL_ZERO: {
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		uint16_t ratio = 0U;
		if (sensors_capture_zero_ratio(&ratio) != 0) {
			return CTRL_ERR_FAULT;
		}
		struct co_cal_config next = g_cfg;
		next.zero_ratio_x10000 = ratio;
		next.cal_flags |= 0x01U;
		/* Zero recalibration invalidates prior span until re-verified (P1-6) */
		next.cal_flags &= (uint8_t)~0x02U;
		if (storage_save_config(&next) != 0) {
			return CTRL_ERR_FAULT;
		}
		g_cfg = next;
		*detail_out = ratio;
		return CTRL_OK;
	}

	case CMD_CAL_SPAN: {
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		if (req->arg_len < 2U) {
			return CTRL_ERR_BAD_ARG;
		}
		uint16_t ref_ppm_x10 = sys_get_le16(req->args);
		uint16_t span = 0U;
		if (sensors_capture_span(&g_cfg, ref_ppm_x10, &span) != 0) {
			return CTRL_ERR_BAD_ARG;
		}
		struct co_cal_config next = g_cfg;
		next.span_uv_per_ppm_x10 = span;
		next.cal_flags |= 0x02U;
		if (storage_save_config(&next) != 0) {
			return CTRL_ERR_FAULT;
		}
		g_cfg = next;
		*detail_out = span;
		return CTRL_OK;
	}

	case CMD_CAL_RESET: {
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		if (is_hazardous_state()) {
			return CTRL_ERR_REJECTED;
		}
		struct co_cal_config prev = g_cfg;
		struct co_cal_config next;

		storage_default_config(&next);
		next.aging_seconds = prev.aging_seconds;

		/* Transactional AFE + NVS update with rollback (P0-3) */
		if (sensors_reconfigure_afe((enum lmp_gain_idx)next.gain_idx, false) != 0) {
			(void)sensors_reconfigure_afe((enum lmp_gain_idx)prev.gain_idx, g_tel.storage_fet_short);
			return CTRL_ERR_FAULT;
		}
		if (storage_save_config(&next) != 0) {
			(void)sensors_reconfigure_afe((enum lmp_gain_idx)prev.gain_idx, g_tel.storage_fet_short);
			return CTRL_ERR_FAULT;
		}
		g_cfg = next;
		return CTRL_OK;
	}

	case CMD_SET_GAIN: {
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		if (is_hazardous_state()) {
			return CTRL_ERR_REJECTED;
		}
		if (req->arg_len < 1U || req->args[0] > (uint8_t)LMP_GAIN_350K) {
			return CTRL_ERR_BAD_ARG;
		}
		enum lmp_gain_idx new_g = (enum lmp_gain_idx)req->args[0];
		enum lmp_gain_idx old_g = (enum lmp_gain_idx)g_cfg.gain_idx;

		struct co_cal_config next = g_cfg;
		next.gain_idx = (uint8_t)new_g;
		next.span_uv_per_ppm_x10 = lmp91000_default_span_uv_per_ppm_x10(new_g);
		next.cal_flags &= (uint8_t)~0x02U;

		/* Transactional: reconfigure AFE, save NVS, rollback AFE if NVS fails (P0-3) */
		if (sensors_reconfigure_afe(new_g, false) != 0) {
			return CTRL_ERR_FAULT;
		}
		if (storage_save_config(&next) != 0) {
			(void)sensors_reconfigure_afe(old_g, false);
			return CTRL_ERR_FAULT;
		}
		g_cfg = next;
		*detail_out = (uint16_t)new_g;
		return CTRL_OK;
	}

	case CMD_SET_THRESHOLDS: {
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		if (req->arg_len < 4U) {
			return CTRL_ERR_BAD_ARG;
		}
		uint16_t pre = sys_get_le16(&req->args[0]);
		uint16_t alm = sys_get_le16(&req->args[2]);
		if (pre < 10U || alm <= pre || alm > 400U) {
			return CTRL_ERR_BAD_ARG;
		}
		struct co_cal_config next = g_cfg;
		next.prewarn_ppm = pre;
		next.alarm_ppm = alm;
		if (storage_save_config(&next) != 0) {
			return CTRL_ERR_FAULT;
		}
		g_cfg = next;
		return CTRL_OK;
	}

	case CMD_CLEAR_LOGS:
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		ble_svc_stop_log_sync();
		if (storage_log_clear_begin() != 0) {
			return CTRL_ERR_BUSY;
		}
		/* Async sector-by-sector erase handled in main loop to protect WDT (P1-1) */
		g_clear_notify_pending = true;
		return CTRL_OK;

	case CMD_SET_FET_SHORT: {
		if (!is_cfg_armed()) {
			return CTRL_ERR_NEED_ARM;
		}
		if (req->arg_len < 1U || req->args[0] > 1U) {
			return CTRL_ERR_BAD_ARG;
		}
		bool en = (req->args[0] == 1U);
		/* Reject entering storage FET-short mode during any hazardous CO state (P0-4) */
		if (en && is_hazardous_state()) {
			return CTRL_ERR_REJECTED;
		}
		if (sensors_reconfigure_afe((enum lmp_gain_idx)g_cfg.gain_idx, en) != 0) {
			return CTRL_ERR_FAULT;
		}
		return CTRL_OK;
	}

	default:
		return CTRL_ERR_BAD_ARG;
	}
}

int main(void)
{
	uint32_t reset_cause = 0U;

	(void)hwinfo_get_reset_cause(&reset_cause);
	(void)hwinfo_clear_reset_cause();
	LOG_INF("=== Camping CO Monitor Rev.C1 Boot (reset_cause=0x%08x) ===", reset_cause);

	bool storage_ok = (storage_init(&g_cfg) == 0);
	(void)oled_ui_init();
	bool alarm_ok = (alarm_init() == 0);
	(void)sensors_init(&g_cfg);

	k_work_init_delayable(&g_btn_poll_work, btn_poll_handler);
	k_work_init_delayable(&g_btn_short_commit_work, btn_short_commit_handler);
	gpio_pin_configure_dt(&g_btn, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&g_btn, GPIO_INT_EDGE_BOTH);
	gpio_init_callback(&g_btn_cb, btn_isr, BIT(g_btn.pin));
	gpio_add_callback(g_btn.port, &g_btn_cb);

	(void)ble_svc_init(enqueue_ble_ctrl, (uint16_t)(reset_cause & 0xFFFFU));

	const struct device *wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
	int wdt_chan = -1;

	if (device_is_ready(wdt)) {
		struct wdt_timeout_cfg wcfg = {
			.window = { .min = 0U, .max = WDT_TIMEOUT_MS },
			.callback = NULL,
			.flags = WDT_FLAG_RESET_SOC,
		};
		wdt_chan = wdt_install_timeout(wdt, &wcfg);
		if (wdt_chan >= 0) {
			(void)wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
		}
	}

	oled_ui_wake(15000U);

	int64_t last_log_ms = 0;
	uint32_t last_aging_uptime_s = 0U;
	uint32_t aging_unsaved_s = 0U;

	while (1) {
		/* 1. Process physical button events */
		atomic_val_t ev = atomic_set(&g_btn_event_flags, 0);

		if (ev & BTN_EVT_LONG) {
			if (g_tel.storage_fet_short) {
				/* Deliberate local long-press exits storage FET mode safely (P0-4) */
				(void)sensors_reconfigure_afe((enum lmp_gain_idx)g_cfg.gain_idx, false);
				oled_ui_wake(15000U);
				alarm_beep_short(g_tel.vbat_mv, (g_tel.flags & FLAG_VBUS_PRESENT) != 0U, 80U);
				LOG_INF("Exited storage FET mode via local long press");
			} else if (!is_hazardous_state()) {
				uint8_t err_mask = sensors_run_electronic_check(
					(enum lmp_gain_idx)g_cfg.gain_idx, false);
				if (alarm_play_selftest(g_tel.vbat_mv, (g_tel.flags & FLAG_VBUS_PRESENT) != 0U)) {
					oled_ui_show_selftest(err_mask);
				}
			}
		} else if (ev & BTN_EVT_DOUBLE) {
			g_arm_until_ms = k_uptime_get() + CFG_ARM_WINDOW_MS;
			ble_svc_boost_advertising();
			oled_ui_wake(30000U);
			alarm_beep_short(g_tel.vbat_mv, (g_tel.flags & FLAG_VBUS_PRESENT) != 0U, 50U);
			LOG_INF("Physical ARM window active for 30 s + BLE fast adv");
		} else if (ev & BTN_EVT_SHORT) {
			if (alarm_get_state() == ALARM_STATE_ALARM) {
				(void)alarm_request_hush(false);
				oled_ui_wake(15000U);
			} else if (oled_ui_is_awake()) {
				oled_ui_next_page();
				oled_ui_wake(15000U);
			} else {
				oled_ui_wake(15000U);
			}
		}

		/* 2. Drain queued BLE control commands in single-owner context (P0-6) */
		struct ble_ctrl_req req;
		while (k_msgq_get(&g_ctrl_msgq, &req, K_NO_WAIT) == 0) {
			uint16_t detail = 0U;
			uint8_t status = execute_ble_ctrl_in_main(&req, &detail);
			/* For async CMD_CLEAR_LOGS, defer final completion notify until erase completes */
			if (req.cmd != CMD_CLEAR_LOGS || status != CTRL_OK) {
				ble_svc_send_ctrl_result(req.cmd, status, detail);
			}
		}

		/* 3. Advance non-blocking flash log clear (1 sector per cycle -> WDT safe, P1-1) */
		if (storage_log_clear_is_busy()) {
			int step_rc = storage_log_clear_step();
			if (step_rc <= 0 && g_clear_notify_pending) {
				g_clear_notify_pending = false;
				ble_svc_send_ctrl_result(CMD_CLEAR_LOGS,
							 (step_rc == 0) ? CTRL_OK : CTRL_ERR_FAULT,
							 0U);
			}
		}

		/* 4. Update cumulative powered conditioning time (only reset counter on save OK, P2-2) */
		uint32_t now_s = (uint32_t)(k_uptime_get() / 1000LL);
		if (now_s > last_aging_uptime_s) {
			uint32_t ds = now_s - last_aging_uptime_s;
			last_aging_uptime_s = now_s;
			if (!g_tel.storage_fet_short && g_cfg.aging_seconds < (100000UL * 3600UL)) {
				g_cfg.aging_seconds += ds;
				aging_unsaved_s += ds;
				if (aging_unsaved_s >= AGING_SAVE_INTERVAL_S) {
					if (storage_save_config(&g_cfg) == 0) {
						aging_unsaved_s = 0U;
					} else {
						storage_ok = false;
					}
				}
			}
		}

		/* 5. Sample sensors & compute CO concentration */
		sensors_sample(&g_cfg, (last_log_ms == 0), &g_tel);
		if (!storage_ok || !alarm_ok) {
			g_tel.fault_mask |= FAULT_STORAGE;
		}
		if (is_cfg_armed()) {
			g_tel.flags |= FLAG_CFG_ARMED;
		}
		g_tel.unix_ts = g_wall_synced ? (uint32_t)((int64_t)g_tel.uptime_s + g_unix_offset_s) : 0U;

		/* 6. Update monotonic alarm state machine */
		bool ble_conn = ble_svc_is_connected();
		bool alarm_changed = alarm_update(&g_cfg, &g_tel, ble_conn);

		/* 7. Append circular flash log (skip while clearing) */
		int64_t now_ms = k_uptime_get();
		if (!storage_log_clear_is_busy() &&
		    (alarm_changed || last_log_ms == 0 || (now_ms - last_log_ms) >= LOG_INTERVAL_MS)) {
			struct co_log_record rec = {
				.seq = 0U,
				.ts_s = g_wall_synced ? g_tel.unix_ts : (g_tel.uptime_s | 0x80000000UL),
				.co_ppm_x10 = g_tel.co_ppm_x10,
				.temp_c_x100 = g_tel.temp_c_x100,
				.rh_x100 = g_tel.rh_x100,
				.vbat_mv = g_tel.vbat_mv,
			};
			if (storage_log_append(&rec) != 0) {
				g_tel.fault_mask |= FAULT_STORAGE;
			}
			last_log_ms = now_ms;
		}

		/* 8. Publish telemetry & diagnostics over BLE */
		ble_svc_update(&g_tel, &g_cfg);

		/* 9. Refresh power-gated OLED */
		oled_ui_tick(&g_tel, &g_cfg, ble_conn, storage_log_get_count());

		/* 10. Feed hardware watchdog after healthy cycle completion */
		if (wdt_chan >= 0) {
			(void)wdt_feed(wdt, wdt_chan);
		}

		uint32_t sleep_ms;
		if (storage_log_clear_is_busy()) {
			sleep_ms = 20U; /* Fast erase progression while still feeding WDT & servicing BLE */
		} else if (oled_ui_is_awake() ||
			   g_tel.alarm_state == ALARM_STATE_ALARM ||
			   g_tel.alarm_state == ALARM_STATE_PREWARN ||
			   ble_conn) {
			sleep_ms = SAMPLE_FAST_MS;
		} else {
			sleep_ms = SAMPLE_SLOW_MS;
		}
		(void)k_sem_take(&g_wake_sem, K_MSEC(sleep_ms));
	}

	return 0;
}
