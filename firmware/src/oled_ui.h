#ifndef OLED_UI_H_
#define OLED_UI_H_

#include <stdbool.h>
#include <stdint.h>
#include "app_types.h"

#define OLED_PAGE_MAIN   0U
#define OLED_PAGE_TREND  1U
#define OLED_PAGE_DIAG   2U
#define OLED_PAGE_COUNT  3U

int oled_ui_init(void);
void oled_ui_wake(uint32_t duration_ms);
void oled_ui_sleep(void);
bool oled_ui_is_awake(void);
void oled_ui_next_page(void);
uint8_t oled_ui_get_page(void);

/* Shows temporary electronic self-test result banner (NOT a gas test) */
void oled_ui_show_selftest(uint8_t err_mask);

/* Refreshes screen if awake; auto-sleeps cleanly when timeout expires */
void oled_ui_tick(const struct co_telemetry *tel, const struct co_cal_config *cfg,
		  bool ble_connected, uint32_t log_count);

#endif /* OLED_UI_H_ */
