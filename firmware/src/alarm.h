#ifndef ALARM_H_
#define ALARM_H_

#include <stdbool.h>
#include <stdint.h>
#include "app_types.h"

int alarm_init(void);

/*
 * Updates monotonic-time exposure engine, piezo T4 pattern, and RGB LED.
 * Returns true if alarm state transitioned (caller should log/notify immediately).
 */
bool alarm_update(const struct co_cal_config *cfg, struct co_telemetry *tel, bool ble_connected);

/* Request hush (allowed only when active alarm & both raw/filtered < 200 ppm) */
bool alarm_request_hush(bool from_remote);

/* Short audible + RGB electronic self-test pattern (rejected during active alarm/prewarn) */
bool alarm_play_selftest(uint16_t vbat_mv, bool vbus_present);

/* Short single confirmation chirp (suppressed during active alarm) */
void alarm_beep_short(uint16_t vbat_mv, bool vbus_present, uint32_t duration_ms);

enum co_alarm_state alarm_get_state(void);

#endif /* ALARM_H_ */
