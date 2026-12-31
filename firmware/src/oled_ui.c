#include "oled_ui.h"
#include "ble_svc.h"
#include "oled_glyphs.h"
#include "storage.h"

#include <stdio.h>
#include <string.h>
#include <hal/nrf_ficr.h>
#include <zephyr/app_version.h>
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

static int sh1106_flush(void);

static int sh1106_init_seq(void)
{
	static const uint8_t init_cmds[] = {
		0xAE,       /* Display OFF */
		0x02,       /* Lower column start = 2 (SH1106 +2 offset) */
		0x10,       /* Higher column start = 0 */
		0x40,       /* Display start line = 0 */
		0xB0,       /* Page 0 */
		0x81, 0xFF, /* Max contrast (255/255) for smoked black-tea acrylic window */
		0xA1,       /* Segment remap (col 127 -> SEG0) */
		0xA6,       /* Normal display */
		0xA8, 0x3F, /* Multiplex ratio = 64 */
		0xAD, 0x8B, /* SH1106 internal DC-DC charge pump ON */
		0x32,       /* Pump voltage 8.0 V (stable on 3.0 V LDO rail without sag) */
		0xC8,       /* COM scan dec (top-to-bottom) */
		0xD3, 0x00, /* Display offset = 0 */
		0xD5, 0x80, /* Display clock divide */
		0xD9, 0x22, /* Standard SH1106 pre/dis-charge period (0x11 blanks panel) */
		0xDA, 0x12, /* COM pins hardware config */
		0xDB, 0x35, /* Standard SH1106 VCOMH deselect level */
	};

	/* Wait for SH1106 onboard RC reset to release (measured ~43 ms on Rev.C1 1.3" module) */
	int err = -EIO;
	for (int attempt = 0; attempt < 5; attempt++) {
		err = sh1106_cmd(0xAEU);
		if (err == 0) {
			break;
		}
		k_msleep(20);
	}
	if (err != 0) {
		return err;
	}

	for (size_t i = 0; i < sizeof(init_cmds); i++) {
		err = sh1106_cmd(init_cmds[i]);
		if (err != 0) {
			return err;
		}
	}

	/* Clear random power-on GDDRAM BEFORE 0xAF Display ON to prevent snow & inrush surge */
	fb_clear();
	err = sh1106_flush();
	if (err != 0) {
		return err;
	}
	return sh1106_cmd(0xAFU); /* Display ON */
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
	k_msleep(65); /* Measured 1.3" SH1106 onboard RC reset releases at ~43 ms */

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

/* Single-cell 3.7 V LiPo resting OCV curve (0.01C ultra-low standby discharge) */
static uint8_t vbat_to_pct_raw(uint16_t mv)
{
	static const uint16_t ocv_mv[] = {
		3300U, 3500U, 3630U, 3690U, 3730U, 3770U,
		3810U, 3860U, 3930U, 4010U, 4100U, 4180U
	};
	static const uint8_t ocv_pct[] = {
		0U, 5U, 10U, 20U, 30U, 40U,
		50U, 60U, 70U, 80U, 90U, 100U
	};
	const size_t n = ARRAY_SIZE(ocv_mv);

	if (mv >= ocv_mv[n - 1U]) {
		return 100U;
	}
	if (mv <= ocv_mv[0]) {
		return 0U;
	}
	for (size_t i = 0U; i < n - 1U; i++) {
		if (mv <= ocv_mv[i + 1U]) {
			uint32_t span_mv = (uint32_t)(ocv_mv[i + 1U] - ocv_mv[i]);
			uint32_t span_pct = (uint32_t)(ocv_pct[i + 1U] - ocv_pct[i]);
			uint32_t num = (uint32_t)(mv - ocv_mv[i]) * span_pct + (span_mv / 2U);

			return (uint8_t)(ocv_pct[i] + num / span_mv);
		}
	}
	return 100U;
}

static bool g_disp_soc_init;
static uint8_t g_disp_soc_pct;
static bool g_disp_was_on_vbus;

/* Stabilized battery %: monotonic non-rebound on battery, smooth rise on USB charge. */
static void update_display_soc(const struct co_telemetry *tel)
{
	if ((tel->fault_mask & FAULT_ADC) != 0U) {
		return;
	}

	uint8_t flags = tel->flags;
	bool on_vbus = (flags & (FLAG_VBUS_PRESENT | FLAG_CHARGING | FLAG_CHARGE_FULL)) != 0U;
	uint8_t raw = vbat_to_pct_raw(tel->vbat_mv);

	if ((flags & FLAG_CHARGE_FULL) != 0U && tel->vbat_mv >= 4050U) {
		raw = 100U;
	}

	if (!g_disp_soc_init) {
		g_disp_soc_pct = raw;
		g_disp_soc_init = true;
	} else if (on_vbus) {
		/* While charging, allow rise; only drop if charger drops significantly */
		if (raw > g_disp_soc_pct || (uint16_t)raw + 15U < (uint16_t)g_disp_soc_pct) {
			g_disp_soc_pct = raw;
		}
	} else if (g_disp_was_on_vbus) {
		/* Just unplugged USB: re-anchor to true unloaded cell OCV */
		g_disp_soc_pct = raw;
	} else {
		/* On battery: monotonic down only (ignore transient load/temp rebound < 15%) */
		if (raw < g_disp_soc_pct || (uint16_t)raw >= (uint16_t)g_disp_soc_pct + 15U) {
			g_disp_soc_pct = raw;
		}
	}

	g_disp_was_on_vbus = on_vbus;
}

static uint8_t vbat_to_pct(uint16_t mv)
{
	if (g_disp_soc_init) {
		return g_disp_soc_pct;
	}
	return vbat_to_pct_raw(mv);
}

enum ui_align {
	UI_ALIGN_LEFT = 0,
	UI_ALIGN_CENTER = 1,
	UI_ALIGN_RIGHT = 2,
};

/* First ten values index the matching pairs in oled_zh14. */
enum ui_mode {
	UI_MODE_NORMAL,   /* 正常 */
	UI_MODE_PREWARN,  /* 预警 */
	UI_MODE_ALARM,    /* 报警 */
	UI_MODE_AGING,    /* 预热 */
	UI_MODE_UNCAL,    /* 待校 */
	UI_MODE_FAULT,    /* 故障 */
	UI_MODE_OVER,     /* 超限 */
	UI_MODE_HIGH,     /* 偏高 */
	UI_MODE_DISABLED, /* 停用 */
	UI_MODE_BOOT,     /* 启动 */
	UI_MODE_HUSHED,   /* 报警 + HUSH! */
};

enum ui_zh12_id {
	ZH12_TREND, ZH12_DIAG, ZH12_PEAK
};

BUILD_ASSERT(ARRAY_SIZE(oled_zh14) == 2 * UI_MODE_HUSHED);
BUILD_ASSERT(ARRAY_SIZE(oled_zh12) == 2 * (ZH12_PEAK + 1));

static void draw_line(int x0, int y0, int x1, int y1, bool on)
{
	int dx = x1 - x0;
	int dy = y1 - y0;
	int n = MAX(1, MAX(MAX(dx, -dx), MAX(dy, -dy)));

	/* Round the absolute coordinate, including descending half-pixel ties. */
	for (int i = 0; i <= n; i++) {
		int x = x0 * n + i * dx;
		int y = y0 * n + i * dy;

		fb_pixel((x + n / 2) / n, (y + n / 2) / n, on);
	}
}

static void draw_row(int x, int y, uint32_t bits, int width, bool on)
{
	for (int col = 0; col < width; col++) {
		if (bits & BIT(width - 1 - col)) {
			fb_pixel(x + col, y, on);
		}
	}
}

static void draw_mask_u8(int x, int y, const uint8_t *rows, int w, int h, bool on)
{
	for (int i = 0; i < h; i++) {
		draw_row(x, y + i, rows[i], w, on);
	}
}

static void draw_mask_u16(int x, int y, const uint16_t *rows, int w, int h, bool on)
{
	for (int i = 0; i < h; i++) {
		draw_row(x, y + i, rows[i], w, on);
	}
}

static void draw_mask_u32(int x, int y, const uint32_t *rows, int w, int h, bool on)
{
	for (int i = 0; i < h; i++) {
		draw_row(x, y + i, rows[i], w, on);
	}
}

static int glyph_width_prop(unsigned char ch, bool use_mid)
{
	if (ch >= 128U) {
		return use_mid ? 6 : 5;
	}
	uint8_t w = use_mid ? oled_mid_width[ch] : oled_tiny_width[ch];

	if (w == 0U) {
		return use_mid ? 6 : 5;
	}
	return (int)w;
}

static int measure_text_prop(const char *s, bool use_mid, int gap)
{
	if (s == NULL || s[0] == '\0') {
		return 0;
	}
	int total = 0;
	int count = 0;

	for (const char *p = s; *p != '\0'; p++) {
		total += glyph_width_prop((unsigned char)*p, use_mid);
		count++;
	}
	if (count > 1) {
		total += gap * (count - 1);
	}
	return total;
}

static void draw_text_prop(int x, int y, const char *s, bool use_mid,
			   enum ui_align align, bool on, int gap)
{
	if (s == NULL || s[0] == '\0') {
		return;
	}
	int width = measure_text_prop(s, use_mid, gap);

	if (align == UI_ALIGN_RIGHT) {
		x -= (width - 1);
	} else if (align == UI_ALIGN_CENTER) {
		x -= width / 2;
	}

	int h = use_mid ? 9 : 7;

	for (const char *p = s; *p != '\0'; p++) {
		unsigned char ch = (unsigned char)*p;
		int w = glyph_width_prop(ch, use_mid);

		if (ch < 128U) {
			const uint8_t *rows = use_mid ? oled_mid[ch] : oled_tiny[ch];

			draw_mask_u8(x, y, rows, w, h, on);
		}
		x += w + gap;
	}
}

static void draw_zh14_pair(int x, int y, enum ui_mode mode, bool on)
{
	int pair_id = (mode == UI_MODE_HUSHED) ? UI_MODE_ALARM : mode;

	draw_mask_u16(x, y, oled_zh14[pair_id * 2U], 13, 14, on);
	draw_mask_u16(x + 16, y, oled_zh14[pair_id * 2U + 1U], 13, 14, on);
}

static void draw_zh12_pair(int x, int y, enum ui_zh12_id pair_id, bool on)
{
	draw_mask_u16(x, y, oled_zh12[pair_id * 2U], 11, 12, on);
	draw_mask_u16(x + 14, y, oled_zh12[pair_id * 2U + 1U], 11, 12, on);
}

static bool co_readable(const struct co_telemetry *tel)
{
	return !tel->storage_fet_short && tel->co_ppm_x10 >= 0 && tel->co_ppm_x10 <= 9999 &&
	       (tel->meas_state == MEAS_STATE_VALID || tel->meas_state == MEAS_STATE_CONDITIONING ||
		tel->meas_state == MEAS_STATE_UNCALIBRATED);
}

static bool highlight_mode(enum ui_mode mode)
{
	return mode == UI_MODE_PREWARN || mode == UI_MODE_ALARM || mode == UI_MODE_HUSHED ||
	       mode == UI_MODE_OVER || mode == UI_MODE_FAULT || mode == UI_MODE_DISABLED ||
	       mode == UI_MODE_HIGH;
}

static enum ui_mode eval_ui_state(const struct co_telemetry *tel, const struct co_cal_config *cfg)
{
	/* Respect the alarm engine even if a calibration or setup screen is open. */
	if (tel->meas_state == MEAS_STATE_OVER_RANGE ||
	    (tel->meas_state != MEAS_STATE_STORAGE && !tel->storage_fet_short &&
	     tel->co_ppm_x10 > 9999)) {
		return UI_MODE_OVER;
	}

	switch (tel->alarm_state) {
	case ALARM_STATE_ALARM:    return UI_MODE_ALARM;
	case ALARM_STATE_HUSHED:   return UI_MODE_HUSHED;
	case ALARM_STATE_PREWARN:  return UI_MODE_PREWARN;
	case ALARM_STATE_DISABLED: return UI_MODE_DISABLED;
	case ALARM_STATE_OK:       break;
	default:                   return UI_MODE_FAULT;
	}
	if (tel->storage_fet_short) {
		return UI_MODE_DISABLED;
	}

	switch (tel->meas_state) {
	case MEAS_STATE_BOOT:         return UI_MODE_BOOT;
	case MEAS_STATE_CONDITIONING: return UI_MODE_AGING;
	case MEAS_STATE_UNCALIBRATED: return UI_MODE_UNCAL;
	case MEAS_STATE_STORAGE:      return UI_MODE_DISABLED;
	case MEAS_STATE_VALID:        break;
	default:                      return UI_MODE_FAULT;
	}
	if (!co_readable(tel)) {
		return UI_MODE_FAULT;
	}
	/* A threshold crossing may precede a timed alarm. This is a label only. */
	int32_t pre_x10 = cfg->prewarn_ppm * 10;

	if (tel->co_ppm_x10 >= pre_x10 || tel->co_raw_ppm_x10 >= pre_x10) {
		return UI_MODE_HIGH;
	}
	return tel->fault_mask ? UI_MODE_FAULT : UI_MODE_NORMAL;
}

static void draw_main_reading(int16_t co_x10)
{
	if (co_x10 < 0 || co_x10 > 9999) {
		return;
	}

	int int_part = (int)(co_x10 / 10);
	int frac_d = (int)(co_x10 % 10);
	bool use_compact = (co_x10 >= 1000);
	uint8_t digits[3];
	int ndigits = 0;

	if (int_part >= 100) {
		digits[0] = (uint8_t)(int_part / 100);
		digits[1] = (uint8_t)((int_part / 10) % 10);
		digits[2] = (uint8_t)(int_part % 10);
		ndigits = 3;
	} else if (int_part >= 10) {
		digits[0] = (uint8_t)(int_part / 10);
		digits[1] = (uint8_t)(int_part % 10);
		ndigits = 2;
	} else {
		digits[0] = (uint8_t)int_part;
		ndigits = 1;
	}

	int gap = (ndigits == 3) ? 3 : 4;
	int fw = (frac_d == 1) ? 8 : 13;
	int total = 4 + gap + fw;

	for (int i = 0; i < ndigits; i++) {
		int dw = (digits[i] == 1U) ? 12 : (use_compact ? 18 : 19);

		total += dw + gap;
	}

	int x = (88 - total + 1) / 2;

	for (int i = 0; i < ndigits; i++) {
		uint8_t d = digits[i];
		int dw = (d == 1U) ? 12 : (use_compact ? 18 : 19);
		const uint32_t *rows = use_compact ? oled_compact[d] : oled_big[d];

		draw_mask_u32(x, 14, rows, dw, 27, true);
		x += dw + gap;
	}

	fb_rect_fill(x, 37, 4, 4, true);
	x += 4 + gap;
	draw_mask_u32(x, 23, oled_frac[frac_d], fw, 18, true);
}

static void draw_main_gauge(int16_t co_x10, const struct co_cal_config *cfg)
{
	/* Default scale 0..100 ppm. Leave space above a higher user-set alarm. */
	int full_ppm = MAX(100, (cfg->alarm_ppm * 10 + 6) / 7);
	int full_x10 = full_ppm * 10;
	int x = 4 + (119 * MIN(co_x10, full_x10) + full_x10 / 2) / full_x10;
	int pointer = CLAMP(x, 6, 121);
	int t_pre = 4 + (119 * cfg->prewarn_ppm + full_ppm / 2) / full_ppm;
	int t_alm = 4 + (119 * cfg->alarm_ppm + full_ppm / 2) / full_ppm;

	fb_hline(4, 47, 120);
	if (x > 4) {
		fb_rect_fill(4, 46, x - 4, 3, true);
	}

	int ticks[4] = { 4, t_pre, t_alm, 123 };

	for (int i = 0; i < 4; i++) {
		int t = ticks[i];

		fb_rect_fill(t, 45, 1, 5, true);
		if (t < x - 3) {
			fb_pixel(t, 47, false);
		}
	}

	for (int j = 0; j < 3; j++) {
		fb_rect_fill(pointer - 2 + j, 43 + j, 5 - 2 * j, 1, true);
	}
}

static void draw_main_aging(const struct co_cal_config *cfg)
{
	uint32_t aged_s = MIN(cfg->aging_seconds, CO_MON_AGING_TARGET_S);
	uint32_t rem_min = DIV_ROUND_UP(CO_MON_AGING_TARGET_S - aged_s, 60U);
	uint32_t hh = rem_min / 60U;
	uint32_t mm = rem_min % 60U;

	uint8_t h0 = (uint8_t)(hh / 10U);
	uint8_t h1 = (uint8_t)(hh % 10U);
	uint8_t m0 = (uint8_t)(mm / 10U);
	uint8_t m1 = (uint8_t)(mm % 10U);

	int wh0 = (h0 == 1U) ? 12 : 19;
	int wh1 = (h1 == 1U) ? 12 : 19;
	int wm0 = (m0 == 1U) ? 8 : 13;
	int wm1 = (m1 == 1U) ? 8 : 13;
	int total = wh0 + 4 + wh1 + 4 + 3 + 4 + wm0 + 3 + wm1;
	int x = (88 - total) / 2;

	draw_mask_u32(x, 14, oled_big[h0], wh0, 27, true);
	x += wh0 + 4;
	draw_mask_u32(x, 14, oled_big[h1], wh1, 27, true);
	x += wh1 + 4;
	fb_rect_fill(x, 22, 3, 3, true);
	fb_rect_fill(x, 31, 3, 3, true);
	x += 3 + 4;
	draw_mask_u32(x, 23, oled_frac[m0], wm0, 18, true);
	x += wm0 + 3;
	draw_mask_u32(x, 23, oled_frac[m1], wm1, 18, true);

	int fill_w = (aged_s * 120U + CO_MON_AGING_TARGET_S / 2U) / CO_MON_AGING_TARGET_S;

	fb_hline(4, 46, 120);
	fb_rect_fill(4, 45, 1, 3, true);
	if (fill_w > 0) {
		fb_rect_fill(4, 45, fill_w, 3, true);
	}
	fb_rect_fill(123, 45, 1, 3, true);
}

static void draw_main_footer(const struct co_telemetry *tel)
{
	static const uint8_t thermo_icon[11] = {
		28, 20, 20, 20, 20, 54, 107, 93, 107, 54, 28
	};
	static const uint16_t drop_icon[11] = {
		16, 16, 56, 68, 68, 130, 257, 273, 275, 134, 124
	};

	char tbuf[24];
	char hbuf[24];
	bool sht_bad = (tel->fault_mask & FAULT_SHT40) != 0U;

	if (sht_bad || tel->temp_c_x100 == TEMP_C_X100_INVALID) {
		snprintf(tbuf, sizeof(tbuf), "--.-%cC", (char)127);
	} else {
		int32_t t100 = (int32_t)tel->temp_c_x100;
		bool neg = (t100 < 0);
		int32_t abs_t100 = neg ? -t100 : t100;
		int32_t abs_t10 = (abs_t100 + 5) / 10;

		if (abs_t10 == 0) {
			neg = false;
		}
		snprintf(tbuf, sizeof(tbuf), "%s%d.%d%cC",
			 neg ? "-" : "", (int)(abs_t10 / 10), (int)(abs_t10 % 10), (char)127);
	}

	if (sht_bad || tel->rh_x100 == RH_X100_INVALID) {
		snprintf(hbuf, sizeof(hbuf), "--.-%%");
	} else {
		uint32_t rh10 = ((uint32_t)tel->rh_x100 + 5U) / 10U;

		if (rh10 > 1000U) {
			rh10 = 1000U;
		}
		snprintf(hbuf, sizeof(hbuf), "%u.%u%%",
			 (unsigned)(rh10 / 10U), (unsigned)(rh10 % 10U));
	}

	draw_mask_u8(3, 52, thermo_icon, 7, 11, true);
	draw_text_prop(13, 53, tbuf, true, UI_ALIGN_LEFT, true, 2);

	int hum_w = measure_text_prop(hbuf, true, 2);
	int drop_x = 125 - hum_w - 12;

	if (drop_x < 62) {
		drop_x = 62;
	}
	draw_mask_u16(drop_x, 52, drop_icon, 9, 11, true);
	draw_text_prop(124, 53, hbuf, true, UI_ALIGN_RIGHT, true, 2);
}

/* Horizontal positions count records, since a state change can add a log
 * entry before the next periodic sample. Invalid records occupy blank slots.
 */
#define TREND_INTERVALS 60

static int trend_px(int x0, int slot)
{
	return x0 + ((123 - x0) * slot + TREND_INTERVALS / 2) / TREND_INTERVALS;
}

static int trend_py(int32_t val_x10, uint16_t cap)
{
	int32_t cap_x10 = cap * 10;

	return 49 - (20 * MIN(val_x10, cap_x10) + cap_x10 / 2) / cap_x10;
}

static const char *oled_unit_tag(void)
{
	static char tag[2];

	if (tag[0] == '\0') {
		uint64_t devid = ((uint64_t)nrf_ficr_deviceid_get(NRF_FICR, 1) << 32) |
				 (uint64_t)nrf_ficr_deviceid_get(NRF_FICR, 0);

		if (devid == 0x20A88C4ACC3E6C4FULL) {
			tag[0] = 'A';
		} else if (devid == 0x527D95C0B4A7A5D5ULL) {
			tag[0] = 'B';
		} else {
			static const char hex[] = "0123456789ABCDEF";
			tag[0] = hex[devid & 0x0FU];
		}
		tag[1] = '\0';
	}
	return tag;
}

static void render_top_bar(const struct co_telemetry *tel, bool ble_connected, bool danger)
{
	static const uint8_t bt_icon[9] = { 4, 6, 21, 14, 4, 14, 21, 6, 4 };
	static const uint16_t warn_icon[9] = {
		128, 320, 672, 1168, 2184, 4100, 8322, 16385, 32767
	};
	static const int bar_h[3] = { 2, 5, 8 };

	draw_mask_u8(3, 1, bt_icon, 5, 9, true);
	if (!ble_connected) {
		draw_line(11, 3, 16, 8, true);
		draw_line(11, 8, 16, 3, true);
	} else {
		uint8_t bars = ble_svc_signal_bars();

		if (bars > 3U) {
			bars = 3U;
		}
		for (uint8_t j = 0U; j < bars; j++) {
			fb_rect_fill(10 + 4 * (int)j, 10 - bar_h[j], 2, bar_h[j], true);
		}
	}

	uint8_t flags = tel->flags;

	if (danger) {
		draw_mask_u16(25, 1, warn_icon, 15, 9, true);
	} else if ((flags & FLAG_CFG_ARMED) != 0U) {
		int cw = measure_text_prop("CFG", false, 1);

		fb_rect_fill(24, 1, cw + 4, 9, true);
		draw_text_prop(26, 2, "CFG", false, UI_ALIGN_LEFT, false, 1);
	} else if ((flags & FLAG_CHG_TEMP_WARN) != 0U) {
		draw_text_prop(25, 2, "CHG!", false, UI_ALIGN_LEFT, true, 1);
	} else if ((flags & FLAG_CHARGING) != 0U) {
		draw_text_prop(25, 2, "CHG", false, UI_ALIGN_LEFT, true, 1);
	} else if ((flags & FLAG_CHARGE_FULL) != 0U) {
		draw_text_prop(25, 2, "FULL", false, UI_ALIGN_LEFT, true, 1);
	} else {
		/* Distinct rounded pill badge ('A' / 'B') from chip FICR DEVICEID */
		fb_rect_fill(25, 1, 11, 9, true);
		fb_pixel(25, 1, false);
		fb_pixel(35, 1, false);
		fb_pixel(25, 9, false);
		fb_pixel(35, 9, false);
		draw_text_prop(28, 2, oled_unit_tag(), false, UI_ALIGN_LEFT, false, 1);
	}

	int px = 53;

	for (uint8_t i = 0U; i < OLED_PAGE_COUNT; i++) {
		int pw = (i == g_page) ? 9 : 3;

		fb_rect_fill(px, 4, pw, 3, true);
		px += pw + 4;
	}

	char bbuf[16];
	bool adc_bad = (tel->fault_mask & FAULT_ADC) != 0U;
	uint8_t pct = 0U;

	if (adc_bad) {
		snprintf(bbuf, sizeof(bbuf), "--%%");
	} else {
		pct = vbat_to_pct(tel->vbat_mv);
		const char *pfx = "";

		if ((flags & FLAG_CHG_TEMP_WARN) != 0U) {
			pfx = "!";
		} else if ((flags & FLAG_CHARGING) != 0U) {
			pfx = "+";
		}
		snprintf(bbuf, sizeof(bbuf), "%s%u%%", pct == 100U ? "" : pfx, (unsigned)pct);
	}

	draw_text_prop(105, 2, bbuf, false, UI_ALIGN_RIGHT, true, 1);

	fb_rect_fill(110, 2, 14, 1, true);
	fb_rect_fill(110, 9, 14, 1, true);
	fb_rect_fill(109, 3, 1, 6, true);
	fb_rect_fill(124, 3, 1, 6, true);
	fb_rect_fill(126, 4, 1, 4, true);

	if (!adc_bad && pct > 0U) {
		int bw = ((int)pct * 12 + 50) / 100;

		if (bw < 1) {
			bw = 1;
		}
		if (bw > 12) {
			bw = 12;
		}
		fb_rect_fill(111, 4, bw, 4, true);
	}
}

static void render_page_main(const struct co_telemetry *tel,
			     const struct co_cal_config *cfg,
			     bool ble_connected)
{
	enum ui_mode mode = eval_ui_state(tel, cfg);

	render_top_bar(tel, ble_connected, highlight_mode(mode));

	if ((mode == UI_MODE_NORMAL || mode == UI_MODE_HIGH ||
	     (mode == UI_MODE_FAULT && tel->meas_state == MEAS_STATE_VALID &&
	      tel->alarm_state == ALARM_STATE_OK) ||
	     mode == UI_MODE_PREWARN ||
	     mode == UI_MODE_ALARM ||
	     mode == UI_MODE_HUSHED) &&
	    co_readable(tel)) {
		draw_main_reading(tel->co_ppm_x10);
		draw_main_gauge(tel->co_ppm_x10, cfg);
	} else if (mode == UI_MODE_AGING) {
		draw_main_aging(cfg);
	} else {
		fb_rect_fill(18, 26, 21, 4, true);
		fb_rect_fill(48, 26, 21, 4, true);
		if (mode == UI_MODE_OVER) {
			fb_rect_fill(40, 16, 7, 1, true);
			fb_rect_fill(41, 15, 5, 1, true);
			fb_rect_fill(42, 14, 3, 1, true);
			fb_pixel(43, 13, true);
		}
	}

	const char *sub = "CO PPM";

	if (mode == UI_MODE_HUSHED) {
		sub = "HUSH!";
	} else if (mode == UI_MODE_AGING) {
		sub = "HH:MM";
	} else if (mode == UI_MODE_DISABLED) {
		sub = "STOR";
	} else if (mode == UI_MODE_BOOT) {
		sub = "BOOT";
	}

	draw_text_prop(106, 14, sub, false, UI_ALIGN_CENTER, true, 1);

	if (highlight_mode(mode)) {
		fb_rect_fill(88, 24, 37, 16, true);
		fb_rect_fill(89, 23, 35, 18, true);
	}

	draw_zh14_pair(92, 25, mode, !highlight_mode(mode));

	draw_main_footer(tel);
}

static void render_page_trend(const struct co_telemetry *tel, const struct co_cal_config *cfg,
			      bool ble_connected)
{
	static const uint16_t caps[] = {
		5, 10, 15, 20, 30, 50, 70, 100, 150, 200, 300, 500, 750, 1000
	};
	enum ui_mode mode = eval_ui_state(tel, cfg);

	render_top_bar(tel, ble_connected, highlight_mode(mode));

	draw_zh12_pair(3, 12, ZH12_TREND, true);
	draw_text_prop(34, 15, "PPM", false, UI_ALIGN_LEFT, true, 1);

	int16_t samples[TREND_INTERVALS + 1];
	size_t count = 0U;

	/* Do not present conditioning or uncalibrated data as a live CO curve. */
	if (tel->meas_state == MEAS_STATE_VALID && !tel->storage_fet_short) {
		count = storage_recent_co_sparkline(samples, ARRAY_SIZE(samples));
	}

	int max_x10 = -1;

	for (size_t i = 0; i < count; i++) {
		max_x10 = MAX(max_x10, samples[i]);
	}

	if (max_x10 < 0) {
		if (mode == UI_MODE_NORMAL) {
			draw_text_prop(64, 34, "NO DATA", false, UI_ALIGN_CENTER, true, 1);
		} else {
			draw_zh14_pair(50, 31, mode, true);
		}

		draw_text_prop(64, 52, "-- PPM", false, UI_ALIGN_CENTER, true, 1);
		return;
	}

	draw_zh12_pair(64, 12, ZH12_PEAK, true);

	char pbuf[12];
	bool any_over = max_x10 > 9999;

	if (any_over) {
		snprintf(pbuf, sizeof(pbuf), "OVER");
	} else {
		snprintf(pbuf, sizeof(pbuf), "%d.%d", (int)(max_x10 / 10), (int)(max_x10 % 10));
	}
	draw_text_prop(124, 15, pbuf, false, UI_ALIGN_RIGHT, true, 1);

	uint16_t cap = 1000U;

	if (!any_over) {
		for (size_t i = 0U; i < ARRAY_SIZE(caps); i++) {
			if ((int32_t)caps[i] * 10 >= max_x10) {
				cap = caps[i];
				break;
			}
		}
	}

	int x0 = (cap >= 1000U) ? 29 : ((cap >= 100U) ? 23 : 19);
	char cbuf[16];

	snprintf(cbuf, sizeof(cbuf), "%u", (unsigned)cap);
	draw_text_prop(x0 - 4, 26, cbuf, false, UI_ALIGN_RIGHT, true, 1);
	draw_text_prop(x0 - 4, 45, "0", false, UI_ALIGN_RIGHT, true, 1);

	draw_line(x0, 28, x0, 51, true);
	draw_line(x0, 51, 124, 51, true);

	for (int s = 0; s <= TREND_INTERVALS; s += 15) {
		fb_rect_fill(trend_px(x0, s), 51, 1, 2, true);
	}
	for (int k = 0; k <= 2; k++) {
		fb_rect_fill(x0, 29 + 10 * k, 2, 1, true);
	}

	bool connected = false;
	int prev_x = 0, prev_y = 0;

	for (size_t i = 0; i < count; i++) {
		if (samples[i] < 0) {
			connected = false;
			continue;
		}
		int slot = (int)(ARRAY_SIZE(samples) - count + i);
		int x = trend_px(x0, slot);
		int y = trend_py(samples[i], cap);

		if (connected) {
			draw_line(prev_x, prev_y, x, y, true);
		} else {
			fb_pixel(x, y, true);
		}
		if (slot != 0 && slot % 2 == 0) {
			int phase = (slot % 4 == 0) ? 2 : 0;

			for (int j = y + 4; j < 51; j++) {
				if ((j + phase) % 4 == 0) {
					fb_pixel(x, j, true);
				}
			}
		}
		connected = true;
		prev_x = x;
		prev_y = y;
	}

	if (connected) {
		fb_rect_fill(prev_x - 1, prev_y - 1, 3, 3, true);
	}

	draw_text_prop(x0, 55, "-60", false, UI_ALIGN_CENTER, true, 1);
	draw_text_prop(trend_px(x0, 30), 55, "-30", false, UI_ALIGN_CENTER, true, 1);
	draw_text_prop(125, 55, "LAST", false, UI_ALIGN_RIGHT, true, 1);
}

static void render_page_diag(const struct co_telemetry *tel,
			     const struct co_cal_config *cfg,
			     bool ble_connected,
			     uint32_t log_count)
{
	enum ui_mode mode = eval_ui_state(tel, cfg);

	render_top_bar(tel, ble_connected, highlight_mode(mode));

	draw_zh12_pair(3, 12, ZH12_DIAG, true);
	{
		char ver_buf[16];

		snprintf(ver_buf, sizeof(ver_buf), "V%s", APP_VERSION_STRING);
		draw_text_prop(34, 15, ver_buf, false, UI_ALIGN_LEFT, true, 1);
	}

	static const char *const statuses[] = {
		[UI_MODE_NORMAL] = "SYS OK", [UI_MODE_PREWARN] = "WARN",
		[UI_MODE_ALARM] = "ALARM", [UI_MODE_HUSHED] = "HUSH!",
		[UI_MODE_DISABLED] = "STOR OFF", [UI_MODE_BOOT] = "BOOT",
		[UI_MODE_OVER] = "OVER", [UI_MODE_HIGH] = "HIGH",
	};
	char status_buf[24];
	const char *status = statuses[mode];

	switch (mode) {
	case UI_MODE_NORMAL:
		/* Distinguish nominal factory span (zero-only) from two-point gas calibration */
		status = ((cfg->cal_flags & 0x02U) != 0U) ? "SYS OK" : "OK NOM";
		break;
	case UI_MODE_FAULT:
		if (tel->meas_state == MEAS_STATE_AFE_FAULT ||
		    (tel->fault_mask & (FAULT_LMP_I2C | FAULT_LMP_READBACK))) {
			status = "AFE ERR";
		} else if (tel->fault_mask) {
			snprintf(status_buf, sizeof(status_buf), "FLT %02X", (unsigned)tel->fault_mask);
			status = status_buf;
		} else {
			status = "SENS ERR";
		}
		break;
	case UI_MODE_AGING: {
		uint32_t aged_s = MIN(cfg->aging_seconds, CO_MON_AGING_TARGET_S);
		uint32_t rem_h = DIV_ROUND_UP(CO_MON_AGING_TARGET_S - aged_s, 3600U);

		snprintf(status_buf, sizeof(status_buf), "WARM %uh", (unsigned)rem_h);
		status = status_buf;
		break;
	}
	case UI_MODE_UNCAL:
		snprintf(status_buf, sizeof(status_buf), "CAL Z%c S%c",
			 (cfg->cal_flags & 1U) ? '+' : '-', (cfg->cal_flags & 2U) ? '+' : '-');
		status = status_buf;
		break;
	default:
		break;
	}
	draw_text_prop(124, 15, status, false, UI_ALIGN_RIGHT, true, 1);

	char vbat_buf[32];
	char afe_buf[32];
	char vout_buf[32];
	char sht_buf[32];

	if (tel->fault_mask & FAULT_ADC) {
		snprintf(vbat_buf, sizeof(vbat_buf), "ADC ERR");
	} else {
		uint32_t cv = ((uint32_t)tel->vbat_mv + 5U) / 10U;
		const char *vsfx = "";

		if ((tel->flags & FLAG_CHG_TEMP_WARN) != 0U) {
			vsfx = " CHG!";
		} else if ((tel->flags & FLAG_CHARGING) != 0U) {
			vsfx = " CHG";
		} else if ((tel->flags & FLAG_CHARGE_FULL) != 0U) {
			vsfx = " FULL";
		} else if ((tel->fault_mask & FAULT_VBAT_LOW) != 0U) {
			vsfx = " LOW";
		} else if ((tel->flags & FLAG_VBUS_PRESENT) != 0U) {
			vsfx = " USB";
		}
		snprintf(vbat_buf, sizeof(vbat_buf), "%u.%02u V%s",
			 (unsigned)(cv / 100U), (unsigned)(cv % 100U), vsfx);
	}

	if ((tel->fault_mask & FAULT_LMP_I2C) != 0U) {
		snprintf(afe_buf, sizeof(afe_buf), "I2C ERR");
	} else if ((tel->fault_mask & FAULT_LMP_READBACK) != 0U) {
		snprintf(afe_buf, sizeof(afe_buf), "RB ERR");
	} else if ((tel->fault_mask & FAULT_ADC) != 0U && tel->afe_vdd_mv == 0U) {
		snprintf(afe_buf, sizeof(afe_buf), "ADC ERR");
	} else {
		const char *gstr = "?";

		if (!(tel->flags & FLAG_CFG_ARMED)) {
			gstr = "";
		} else if (tel->gain_idx == LMP_GAIN_35K) {
			gstr = "35K";
		} else if (tel->gain_idx == LMP_GAIN_120K) {
			gstr = "120K";
		} else if (tel->gain_idx == LMP_GAIN_350K) {
			gstr = "350K";
		}
		snprintf(afe_buf, sizeof(afe_buf), "%u mV%s%s",
			 (unsigned)tel->afe_vdd_mv, *gstr ? " " : "", gstr);
	}

	if ((tel->fault_mask & FAULT_ADC) != 0U && tel->co_vout_mv == 0U) {
		snprintf(vout_buf, sizeof(vout_buf), "ADC ERR");
	} else if ((tel->fault_mask & FAULT_VOUT_LOW) != 0U) {
		snprintf(vout_buf, sizeof(vout_buf), "%u mV LO", (unsigned)tel->co_vout_mv);
	} else if ((tel->fault_mask & FAULT_VOUT_HIGH) != 0U) {
		snprintf(vout_buf, sizeof(vout_buf), "%u mV HI", (unsigned)tel->co_vout_mv);
	} else if (tel->storage_fet_short || tel->meas_state == MEAS_STATE_STORAGE) {
		snprintf(vout_buf, sizeof(vout_buf), "%u mV FET", (unsigned)tel->co_vout_mv);
	} else {
		snprintf(vout_buf, sizeof(vout_buf), "%u mV", (unsigned)tel->co_vout_mv);
	}

	bool sht_err = (tel->fault_mask & FAULT_SHT40) ||
		       tel->temp_c_x100 == TEMP_C_X100_INVALID || tel->rh_x100 == RH_X100_INVALID;
	const char *sstr = sht_err ? "ERR" : "OK";
	bool armed = (tel->flags & FLAG_CFG_ARMED) != 0U;

	if (!armed) {
		snprintf(sht_buf, sizeof(sht_buf), "%s", sstr);
	} else if (tel->fault_mask & FAULT_STORAGE) {
		snprintf(sht_buf, sizeof(sht_buf), "%s / ERR", sstr);
	} else {
		snprintf(sht_buf, sizeof(sht_buf), "%s / %lu", sstr, (unsigned long)log_count);
	}

	const char *labels[4] = { "VBAT", "AFE", "VOUT", armed ? "SHT/LOG" : "SHT40" };
	const char *values[4] = { vbat_buf, afe_buf, vout_buf, sht_buf };

	for (int i = 0; i < 4; i++) {
		int y = 26 + 10 * i;

		draw_text_prop(4, y, labels[i], false, UI_ALIGN_LEFT, true, 1);
		draw_text_prop(123, y, values[i], false, UI_ALIGN_RIGHT, true, 1);
	}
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

	/* Track stabilized battery SoC even while OLED is asleep */
	update_display_soc(tel);

	/* An incoming warning takes precedence over a self-test or secondary page. */
	bool urgent = tel->alarm_state == ALARM_STATE_ALARM ||
		      tel->alarm_state == ALARM_STATE_PREWARN ||
		      tel->meas_state == MEAS_STATE_OVER_RANGE;
	bool alerting = urgent || tel->alarm_state == ALARM_STATE_HUSHED;
	static bool was_alerting;

	if (alerting) {
		g_selftest_until_ms = 0;
		if (!was_alerting || tel->alarm_state == ALARM_STATE_ALARM) {
			g_page = OLED_PAGE_MAIN;
		}
	}
	was_alerting = alerting;

	bool force_awake = urgent ||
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
		render_page_trend(tel, cfg, ble_connected);
	} else if (g_page == OLED_PAGE_DIAG) {
		render_page_diag(tel, cfg, ble_connected, log_count);
	} else {
		render_page_main(tel, cfg, ble_connected);
	}

	if (sh1106_flush() != 0) {
		/* Fail-safe: never leave Q4 powered on a wedged OLED */
		oled_power_off();
	}
}
