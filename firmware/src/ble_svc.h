#ifndef BLE_SVC_H_
#define BLE_SVC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

/* Enqueued control request handed off from BT RX thread to single-owner main loop */
struct ble_ctrl_req {
	uint8_t cmd;
	uint8_t arg_len;
	uint8_t args[15];
};

typedef int (*ble_ctrl_enqueue_cb_t)(const struct ble_ctrl_req *req);

int ble_svc_init(ble_ctrl_enqueue_cb_t enqueue_cb, uint16_t reset_reason);
bool ble_svc_is_connected(void);
/* True while actively connected OR within 65 s of a valid CO GATT peer access (Hub poll). */
bool ble_svc_is_linked(void);
bool ble_svc_is_healthy(void);

/* OLED only. Get cached 1..3 bars (0 if unknown) and request a refresh if due. */
uint8_t ble_svc_signal_bars(void);

/* Trigger 60 s high-visibility 100 ms advertising burst */
void ble_svc_boost_advertising(void);

/* Update cached telemetry + config diagnostics, refresh adv mfg data, and notify */
void ble_svc_update(const struct co_telemetry *tel, const struct co_cal_config *cfg);

/* Send 4-byte command completion result notification from main thread */
void ble_svc_send_ctrl_result(uint8_t cmd, uint8_t status, uint16_t detail);

/* Start or stop O(1) cursor-based history stream on dedicated workqueue */
int ble_svc_start_log_sync(uint32_t from_seq);
void ble_svc_stop_log_sync(void);

#endif /* BLE_SVC_H_ */
