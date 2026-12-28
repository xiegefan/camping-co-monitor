#ifndef STORAGE_H_
#define STORAGE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

/* O(1) cursor for sequential history streaming without quadratic rescans */
struct log_read_cursor {
	uint32_t sectors[64];
	size_t   sector_count;
	size_t   sector_idx;
	uint32_t slot_idx;
	uint32_t from_seq;
	bool     active;
};

int storage_init(struct co_cal_config *cfg_out);
void storage_default_config(struct co_cal_config *cfg);
int storage_save_config(const struct co_cal_config *cfg);

/* Wear-leveled 224 KB circular flash history log */
int storage_log_append(const struct co_log_record *rec);

/* Non-blocking sector-by-sector erase (watchdog-safe) */
int storage_log_clear_begin(void);
bool storage_log_clear_is_busy(void);
/* Erases one 4 KB sector per call. Returns: >0 in progress, 0 done, <0 error */
int storage_log_clear_step(void);

uint32_t storage_log_get_count(void);
uint32_t storage_log_get_newest_seq(void);

/* O(1)-per-record cursor API for BLE history streaming */
int storage_cursor_open(struct log_read_cursor *cur, uint32_t from_seq);
int storage_cursor_next(struct log_read_cursor *cur, struct co_log_record *out,
			size_t max_out, size_t *read_out, bool *eof_out);

/* Returns up to max_out most recent CO values (ppm*10) for OLED sparkline */
size_t storage_recent_co_sparkline(int16_t *out, size_t max_out);

#endif /* STORAGE_H_ */
