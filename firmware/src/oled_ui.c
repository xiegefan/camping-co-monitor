#include "oled_ui.h"
#include "storage.h"

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>

LOG_MODULE_REGISTER(oled_ui, LOG_LEVEL_INF);

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)
#define SH1106_I2C_ADDR  0x3C
#define OLED_W           128
#define OLED_H           64
#define OLED_PAGES       8
#define SH1106_COL_OFF   2 /* 1.3" SH1106 132-col RAM -> +2 offset */

static const struct device *const g_i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
static const struct gpio_dt_spec g_oled_pwr = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, oled_pwr_gpios);

static uint8_t g_fb[OLED_PAGES][OLED_W];
static bool g_powered;
static bool g_i2c_resumed;
static uint8_t g_page = OLED_PAGE_MAIN;
static int64_t g_sleep_at_ms;
static int64_t g_selftest_until_ms;
static uint8_t g_selftest_mask;

/* Compact 5x7 ASCII font (characters 0x20 ' ' .. 0x5F '_') */
static const uint8_t FONT5X7[][5] = {
	{0x00,0x00,0x00,0x00,0x00}, /* ' ' */
	{0x00,0x00,0x5F,0x00,0x00}, /* '!' */
	{0x00,0x07,0x00,0x07,0x00}, /* '"' */
	{0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
	{0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
	{0x23,0x13,0x08,0x64,0x62}, /* '%' */
	{0x36,0x49,0x55,0x22,0x50}, /* '&' */
	{0x00,0x05,0x03,0x00,0x00}, /* ''' */
	{0x00,0x1C,0x22,0x41,0x00}, /* '(' */
	{0x00,0x41,0x22,0x1C,0x00}, /* ')' */
	{0x14,0x08,0x3E,0x08,0x14}, /* '*' */
	{0x08,0x08,0x3E,0x08,0x08}, /* '+' */
	{0x00,0x50,0x30,0x00,0x00}, /* ',' */
	{0x08,0x08,0x08,0x08,0x08}, /* '-' */
	{0x00,0x60,0x60,0x00,0x00}, /* '.' */
	{0x20,0x10,0x08,0x04,0x02}, /* '/' */
	{0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
	{0x00,0x42,0x7F,0x40,0x00}, /* '1' */
	{0x42,0x61,0x51,0x49,0x46}, /* '2' */
	{0x21,0x41,0x45,0x4B,0x31}, /* '3' */
	{0x18,0x14,0x12,0x7F,0x10}, /* '4' */
	{0x27,0x45,0x45,0x45,0x39}, /* '5' */
	{0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
	{0x01,0x71,0x09,0x05,0x03}, /* '7' */
	{0x36,0x49,0x49,0x49,0x36}, /* '8' */
	{0x06,0x49,0x49,0x29,0x1E}, /* '9' */
	{0x00,0x36,0x36,0x00,0x00}, /* ':' */
	{0x00,0x56,0x36,0x00,0x00}, /* ';' */
	{0x08,0x14,0x22,0x41,0x00}, /* '<' */
	{0x14,0x14,0x14,0x14,0x14}, /* '=' */
	{0x00,0x41,0x22,0x14,0x08}, /* '>' */
	{0x02,0x01,0x51,0x09,0x06}, /* '?' */
	{0x32,0x49,0x79,0x41,0x3E}, /* '@' */
	{0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
	{0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
	{0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
	{0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
	{0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
	{0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
	{0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
	{0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
	{0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
	{0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
	{0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
	{0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
	{0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
	{0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
	{0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
	{0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
	{0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
	{0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
	{0x46,0x49,0x49,0x49,0x31}, /* 'S' */
	{0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
	{0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
	{0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
	{0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
	{0x63,0x14,0x08,0x14,0x63}, /* 'X' */
	{0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
	{0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
	{0x00,0x7F,0x41,0x41,0x00}, /* '[' */
	{0x02,0x04,0x08,0x10,0x20}, /* '\' */
	{0x00,0x41,0x41,0x7F,0x00}, /* ']' */
	{0x04,0x02,0x01,0x02,0x04}, /* '^' */
	{0x40,0x40,0x40,0x40,0x40}, /* '_' */
};

static void fb_clear(void)
{
	memset(g_fb, 0, sizeof(g_fb));
}

static void fb_pixel(int x, int y, bool on)
{
	if (x < 0 || x >= OLED_W || y < 0 || y >= OLED_H) {
		return;
	}
	if (on) {
		g_fb[y >> 3][x] |= (uint8_t)(1U << (y & 7));
	} else {
		g_fb[y >> 3][x] &= (uint8_t)~(1U << (y & 7));
	}
}

static void fb_hline(int x, int y, int w)
{
	for (int i = 0; i < w; i++) {
		fb_pixel(x + i, y, true);
	}
}

static void fb_rect_fill(int x, int y, int w, int h, bool on)
{
	for (int dy = 0; dy < h; dy++) {
		for (int dx = 0; dx < w; dx++) {
			fb_pixel(x + dx, y + dy, on);
		}
	}
}

static void fb_char(int x, int y, char ch, int scale, bool invert)
{
	if (ch >= 'a' && ch <= 'z') {
		ch = (char)(ch - 'a' + 'A');
	}
	if (ch < 0x20 || ch > 0x5F) {
		ch = '?';
	}
	const uint8_t *glyph = FONT5X7[ch - 0x20];

	for (int col = 0; col < 5; col++) {
		uint8_t bits = glyph[col];
		for (int row = 0; row < 7; row++) {
			bool on = ((bits >> row) & 1U) != 0U;
			if (invert) {
				on = !on;
			}
			for (int sy = 0; sy < scale; sy++) {
				for (int sx = 0; sx < scale; sx++) {
					fb_pixel(x + col * scale + sx, y + row * scale + sy, on);
				}
			}
		}
	}
	if (invert) {
		fb_rect_fill(x + 5 * scale, y, scale, 7 * scale, true);
	}
}

static void fb_text(int x, int y, const char *s, int scale, bool invert)
{
	int cx = x;

	while (*s) {
		fb_char(cx, y, *s++, scale, invert);
		cx += 6 * scale;
	}
}

static int sh1106_cmd(uint8_t cmd)
{
	uint8_t buf[2] = { 0x00U, cmd };

	return i2c_write(g_i2c1, buf, sizeof(buf), SH1106_I2C_ADDR);
}

static int sh1106_init_seq(void)
{
	static const uint8_t init_cmds[] = {
		0xAE,       /* Display OFF */
		0x02,       /* Lower column start = 2 (SH1106 +2 offset) */
		0x10,       /* Higher column start = 0 */
		0x40,       /* Display start line = 0 */
		0xB0,       /* Page 0 */
		0x81, 0xDF, /* High contrast for smoked black-tea acrylic window */
		0xA1,       /* Segment remap (col 127 -> SEG0) */
		0xA6,       /* Normal display */
		0xA8, 0x3F, /* Multiplex ratio = 64 */
		0xAD, 0x8B, /* SH1106 internal DC-DC charge pump ON */
		0x32,       /* Pump voltage 8.0 V */
		0xC8,       /* COM scan dec (top-to-bottom) */
		0xD3, 0x00, /* Display offset = 0 */
		0xD5, 0x80, /* Display clock divide */
		0xD9, 0x22, /* Pre-charge period */
		0xDA, 0x12, /* COM pins hardware config */
		0xDB, 0x35, /* VCOMH deselect level */
		0xAF,       /* Display ON */
	};

	for (size_t i = 0; i < sizeof(init_cmds); i++) {
		int err = sh1106_cmd(init_cmds[i]);
		if (err != 0) {
			return err;
		}
	}
	return 0;
}

static int sh1106_flush(void)
{
	uint8_t tx[1 + OLED_W];

	tx[0] = 0x40U; /* Data stream */
	for (uint8_t p = 0; p < OLED_PAGES; p++) {
		int err = sh1106_cmd((uint8_t)(0xB0U + p));
		if (err != 0) {
			return err;
		}
		err = sh1106_cmd((uint8_t)(0x00U | (SH1106_COL_OFF & 0x0FU)));
		if (err != 0) {
			return err;
		}
		err = sh1106_cmd((uint8_t)(0x10U | ((SH1106_COL_OFF >> 4) & 0x0FU)));
		if (err != 0) {
			return err;
		}
		memcpy(&tx[1], g_fb[p], OLED_W);
		err = i2c_write(g_i2c1, tx, sizeof(tx), SH1106_I2C_ADDR);
		if (err != 0) {
			return err;
		}
	}
	return 0;
}

/*
 * Single-owner zero-leakage power-off sequence:
 *   1. Best-effort 0xAE Display OFF (even if it fails, continue!)
 *   2. Suspend I2C1 so pinctrl sleep disconnects P0.07/P0.08 (Hi-Z, no pull-up)
 *   3. Cut Q4 AO3401A power gate (OLED_PWR_EN_N = INACTIVE/HIGH)
 */
static void oled_power_off(void)
{
	if (g_powered && g_i2c_resumed) {
		(void)sh1106_cmd(0xAEU);
	}
	if (g_i2c_resumed) {
		int perr = pm_device_action_run(g_i2c1, PM_DEVICE_ACTION_SUSPEND);
		enum pm_device_state pstate = PM_DEVICE_STATE_ACTIVE;

		(void)pm_device_state_get(g_i2c1, &pstate);
		if (perr == 0 || perr == -EALREADY || pstate == PM_DEVICE_STATE_SUSPENDED) {
			g_i2c_resumed = false;
		} else {
			LOG_ERR("I2C1 suspend failed (err=%d, state=%d); retrying", perr, (int)pstate);
			perr = pm_device_action_run(g_i2c1, PM_DEVICE_ACTION_SUSPEND);
			(void)pm_device_state_get(g_i2c1, &pstate);
			g_i2c_resumed = (pstate != PM_DEVICE_STATE_SUSPENDED);
		}
	}
	k_msleep(2);
	if (!g_i2c_resumed) {
		gpio_pin_set_dt(&g_oled_pwr, 0); /* Active-LOW inactive -> HIGH -> Q4 OFF */
		g_powered = false;
	}
}

/*
 * Single-owner power-on sequence:
 *   1. Turn on Q4 (OLED_PWR_EN_N = ACTIVE/LOW)
 *   2. Wait 20 ms for C20 + SH1106 VDD rail to stabilize
 *   3. Resume I2C1
 *   4. Run full SH1106 init sequence
 */
static int oled_power_on(void)
{
	if (g_powered) {
		return 0;
	}
	gpio_pin_set_dt(&g_oled_pwr, 1); /* Active-LOW active -> LOW -> Q4 ON */
	k_msleep(20);

	int err = pm_device_action_run(g_i2c1, PM_DEVICE_ACTION_RESUME);

	if (err != 0 && err != -EALREADY) {
		oled_power_off();
		return err;
	}
	g_i2c_resumed = true;

	err = sh1106_init_seq();
	if (err != 0) {
		LOG_WRN("SH1106 init failed (err=%d); OLED unplugged or bus error", err);
		oled_power_off();
		return err;
	}
	g_powered = true;
	return 0;
}

int oled_ui_init(void)
{
	if (!device_is_ready(g_i2c1)) {
		LOG_ERR("I2C1 device not ready");
		return -ENODEV;
	}
	gpio_pin_configure_dt(&g_oled_pwr, GPIO_OUTPUT_INACTIVE);

	/* Immediately suspend I2C1 at cold boot so P0.07/P0.08 are Hi-Z with Q4 OFF */
	(void)pm_device_action_run(g_i2c1, PM_DEVICE_ACTION_SUSPEND);
	g_i2c_resumed = false;
	g_powered = false;
	return 0;
}

void oled_ui_wake(uint32_t duration_ms)
{
	int64_t target = k_uptime_get() + (int64_t)duration_ms;

	if (target > g_sleep_at_ms) {
		g_sleep_at_ms = target;
	}
}

void oled_ui_sleep(void)
{
	g_sleep_at_ms = 0;
	oled_power_off();
}

bool oled_ui_is_awake(void)
{
	return g_powered;
}

void oled_ui_next_page(void)
{
	g_page = (uint8_t)((g_page + 1U) % OLED_PAGE_COUNT);
}

uint8_t oled_ui_get_page(void)
{
	return g_page;
}

void oled_ui_show_selftest(uint8_t err_mask)
{
	g_selftest_mask = err_mask;
	g_selftest_until_ms = k_uptime_get() + 4000LL;
	oled_ui_wake(6000U);
}

static uint8_t vbat_to_pct(uint16_t mv)
{
	if (mv >= 4150U) {
		return 100U;
	}
	if (mv <= 3300U) {
		return 0U;
	}
	return (uint8_t)(((uint32_t)(mv - 3300U) * 100U) / (4150U - 3300U));
}

static void render_top_bar(const struct co_telemetry *tel, bool ble_connected)
{
	char line[24];
	const char *chg = "";

	if (tel->flags & FLAG_CHG_TEMP_WARN) {
		chg = "TMP!";
	} else if (tel->flags & FLAG_CHARGE_FULL) {
		chg = "FULL";
	} else if (tel->flags & FLAG_CHARGING) {
		chg = "CHG";
	}

	snprintf(line, sizeof(line), "%s %3u%%%s",
		 ble_connected ? "BLE" : "CO ",
		 (unsigned)vbat_to_pct(tel->vbat_mv),
		 chg[0] ? chg : "");
	fb_text(0, 0, "CO-C1", 1, false);
	fb_text(44, 0, line, 1, false);
	fb_hline(0, 9, OLED_W);
}

static void render_page_main(const struct co_telemetry *tel, const struct co_cal_config *cfg,
			     bool ble_connected)
{
	char buf[24];

	render_top_bar(tel, ble_connected);

	/* Center large CO value or explicit fault banner (NEVER fake 0 ppm on fault!) */
	if (tel->meas_state == MEAS_STATE_AFE_FAULT) {
		fb_rect_fill(0, 14, OLED_W, 18, true);
		fb_text(8, 16, "AFE FAULT", 2, true);
	} else if (tel->meas_state == MEAS_STATE_SENSOR_FAULT) {
		fb_rect_fill(0, 14, OLED_W, 18, true);
		fb_text(4, 16, "CELL FAULT", 2, true);
	} else if (tel->meas_state == MEAS_STATE_OVER_RANGE) {
		fb_rect_fill(0, 14, OLED_W, 18, true);
		fb_text(4, 16, "OVER RANGE", 2, true);
	} else if (tel->meas_state == MEAS_STATE_STORAGE || tel->storage_fet_short) {
		fb_rect_fill(0, 14, OLED_W, 18, true);
		fb_text(4, 16, "MON OFF!", 2, true);
	} else {
		int16_t v = tel->co_ppm_x10;
		snprintf(buf, sizeof(buf), "%d.%d", v / 10, (v < 0 ? -v : v) % 10);
		fb_text(4, 15, buf, 2, false);
		fb_text(98, 22, "PPM", 1, false);
	}

	/* Status strip */
	const char *status_str = "AUX OK";
	bool inv = false;

	if (tel->flags & FLAG_CFG_ARMED) {
		status_str = "CFG ARMED 30S";
		inv = true;
	} else if (tel->alarm_state == ALARM_STATE_ALARM) {
		status_str = "!! CO ALARM !!";
		inv = true;
	} else if (tel->alarm_state == ALARM_STATE_HUSHED) {
		status_str = "ALARM HUSHED";
		inv = true;
	} else if (tel->alarm_state == ALARM_STATE_PREWARN) {
		status_str = "CO PRE-WARN";
		inv = true;
	} else if (tel->alarm_state == ALARM_STATE_DISABLED) {
		status_str = "STORAGE FET ON";
		inv = true;
	} else if (tel->meas_state == MEAS_STATE_CONDITIONING) {
		snprintf(buf, sizeof(buf), "AGING %lu/48H", (unsigned long)(cfg->aging_seconds / 3600UL));
		status_str = buf;
	} else if (tel->meas_state == MEAS_STATE_UNCALIBRATED) {
		status_str = "UNCALIBRATED";
	}
	if (inv) {
		fb_rect_fill(0, 36, OLED_W, 11, true);
	}
	fb_text(4, 38, status_str, 1, inv);

	/* Bottom environment & battery row */
	if (tel->temp_c_x100 != TEMP_C_X100_INVALID) {
		snprintf(buf, sizeof(buf), "%d.%dC %u%% %u.%02uV",
			 tel->temp_c_x100 / 100,
			 (tel->temp_c_x100 < 0 ? -tel->temp_c_x100 : tel->temp_c_x100) % 100 / 10,
			 (unsigned)(tel->rh_x100 / 100U),
			 (unsigned)(tel->vbat_mv / 1000U),
			 (unsigned)((tel->vbat_mv % 1000U) / 10U));
	} else {
		snprintf(buf, sizeof(buf), "SHT ERR  %u.%02uV",
			 (unsigned)(tel->vbat_mv / 1000U),
			 (unsigned)((tel->vbat_mv % 1000U) / 10U));
	}
	fb_hline(0, 52, OLED_W);
	fb_text(0, 55, buf, 1, false);
}

static void render_page_trend(const struct co_telemetry *tel, bool ble_connected)
{
	int16_t pts[64];
	size_t n = storage_recent_co_sparkline(pts, ARRAY_SIZE(pts));
	int16_t max_v = 500; /* Min full-scale 50.0 ppm */
	char buf[24];

	render_top_bar(tel, ble_connected);

	for (size_t i = 0; i < n; i++) {
		if (pts[i] != CO_PPM_X10_INVALID && pts[i] != CO_PPM_X10_OVERRANGE && pts[i] > max_v) {
			max_v = pts[i];
		}
	}

	snprintf(buf, sizeof(buf), "TREND %uP MAX:%d", (unsigned)n, max_v / 10);
	fb_text(0, 12, buf, 1, false);

	/* Plot area y=[22..61], x=[0..127] (2 px per point) */
	fb_hline(0, 62, OLED_W);
	for (size_t i = 0; i < n; i++) {
		int16_t v = pts[i];
		if (v < 0 || v == CO_PPM_X10_INVALID) {
			v = 0;
		} else if (v == CO_PPM_X10_OVERRANGE || v > max_v) {
			v = max_v;
		}
		int h = (int)(((int32_t)v * 38) / max_v);
		if (h < 1 && v > 0) {
			h = 1;
		}
		int x = (int)(i * 2U);
		fb_rect_fill(x, 61 - h, 2, h + 1, true);
	}
}

static void render_page_diag(const struct co_telemetry *tel, const struct co_cal_config *cfg,
			     uint32_t log_count)
{
	static const char *const gain_names[] = { "35K", "120K", "350K" };
	char buf[24];
	const char *gname = (cfg->gain_idx <= LMP_GAIN_350K) ? gain_names[cfg->gain_idx] : "?";

	fb_text(0, 0, "DIAG / REV.C1", 1, false);
	fb_hline(0, 9, OLED_W);

	snprintf(buf, sizeof(buf), "VO:%uM VD:%uM", (unsigned)tel->co_vout_mv, (unsigned)tel->afe_vdd_mv);
	fb_text(0, 12, buf, 1, false);

	snprintf(buf, sizeof(buf), "G:%s Z:%u S:%u",
		 gname, (unsigned)cfg->zero_ratio_x10000, (unsigned)cfg->span_uv_per_ppm_x10);
	fb_text(0, 22, buf, 1, false);

	snprintf(buf, sizeof(buf), "AGE:%luH LOG:%lu",
		 (unsigned long)(cfg->aging_seconds / 3600UL), (unsigned long)log_count);
	fb_text(0, 32, buf, 1, false);

	snprintf(buf, sizeof(buf), "FLT:%02X CAL:%c%c",
		 (unsigned)tel->fault_mask,
		 (cfg->cal_flags & 1U) ? 'Z' : '-',
		 (cfg->cal_flags & 2U) ? 'S' : '-');
	fb_text(0, 42, buf, 1, false);

	fb_text(0, 54, "AUX ONLY NOT UL", 1, false);
}

static void render_selftest(void)
{
	char buf[24];

	fb_rect_fill(0, 0, OLED_W, 11, true);
	fb_text(6, 2, "HW SELF-TEST", 1, true);

	if (g_selftest_mask == 0U) {
		fb_text(22, 18, "PASS", 2, false);
	} else {
		snprintf(buf, sizeof(buf), "ERR 0x%02X", (unsigned)g_selftest_mask);
		fb_text(4, 18, buf, 2, false);
	}
	fb_text(0, 42, "ELEC CHECK ONLY", 1, false);
	fb_text(0, 53, "NOT A GAS TEST!", 1, false);
}

void oled_ui_tick(const struct co_telemetry *tel, const struct co_cal_config *cfg,
		  bool ble_connected, uint32_t log_count)
{
	int64_t now = k_uptime_get();
	bool force_awake = (tel->alarm_state == ALARM_STATE_ALARM) ||
			   (tel->alarm_state == ALARM_STATE_PREWARN) ||
			   (tel->flags & FLAG_CFG_ARMED) != 0U ||
			   (now < g_selftest_until_ms);

	if (!force_awake && now >= g_sleep_at_ms) {
		if (g_powered) {
			oled_power_off();
		}
		return;
	}

	if (!g_powered) {
		if (oled_power_on() != 0) {
			return;
		}
	}

	fb_clear();
	if (now < g_selftest_until_ms) {
		render_selftest();
	} else if (g_page == OLED_PAGE_TREND) {
		render_page_trend(tel, ble_connected);
	} else if (g_page == OLED_PAGE_DIAG) {
		render_page_diag(tel, cfg, log_count);
	} else {
		render_page_main(tel, cfg, ble_connected);
	}

	if (sh1106_flush() != 0) {
		/* Fail-safe: never leave Q4 powered on a wedged OLED */
		oled_power_off();
	}
}
