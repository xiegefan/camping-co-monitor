#include "ble_svc.h"
#include "storage.h"

#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(ble_svc, LOG_LEVEL_INF);

#define BT_UUID_CO_SVC_VAL   BT_UUID_128_ENCODE(0x7e4a0001, 0x9c2b, 0x4d5e, 0x8a1f, 0x3c6b9e2d0000)
#define BT_UUID_CO_TEL_VAL   BT_UUID_128_ENCODE(0x7e4a0002, 0x9c2b, 0x4d5e, 0x8a1f, 0x3c6b9e2d0000)
#define BT_UUID_CO_CTRL_VAL  BT_UUID_128_ENCODE(0x7e4a0003, 0x9c2b, 0x4d5e, 0x8a1f, 0x3c6b9e2d0000)
#define BT_UUID_CO_HIST_VAL  BT_UUID_128_ENCODE(0x7e4a0004, 0x9c2b, 0x4d5e, 0x8a1f, 0x3c6b9e2d0000)
#define BT_UUID_CO_DIAG_VAL  BT_UUID_128_ENCODE(0x7e4a0005, 0x9c2b, 0x4d5e, 0x8a1f, 0x3c6b9e2d0000)

static struct bt_uuid_128 g_uuid_svc  = BT_UUID_INIT_128(BT_UUID_CO_SVC_VAL);
static struct bt_uuid_128 g_uuid_tel  = BT_UUID_INIT_128(BT_UUID_CO_TEL_VAL);
static struct bt_uuid_128 g_uuid_ctrl = BT_UUID_INIT_128(BT_UUID_CO_CTRL_VAL);
static struct bt_uuid_128 g_uuid_hist = BT_UUID_INIT_128(BT_UUID_CO_HIST_VAL);
static struct bt_uuid_128 g_uuid_diag = BT_UUID_INIT_128(BT_UUID_CO_DIAG_VAL);

static K_MUTEX_DEFINE(g_ble_mutex);

static struct bt_conn *g_conn;
static ble_ctrl_enqueue_cb_t g_enqueue_cb;
static uint16_t g_reset_reason;

static uint8_t g_tel_wire[20];
static uint8_t g_diag_wire[20];
static uint8_t g_mfg_data[10];

static bool g_tel_notify_en;
static bool g_ctrl_notify_en;
static bool g_hist_notify_en;

static bool g_bt_enabled;
static bool g_adv_active;
static bool g_adv_fast;
static bool g_adv_restart_needed;
static uint8_t g_adv_retry_count;
static int64_t g_last_adv_upd_ms;
static uint8_t g_last_adv_state_byte;

/* Dedicated low-priority workqueue for Flash history streaming (isolated from alarm sysworkq!) */
#define HIST_WQ_STACK_SIZE 1536
static K_THREAD_STACK_DEFINE(g_hist_wq_stack, HIST_WQ_STACK_SIZE);
static struct k_work_q g_hist_wq;
static struct k_work_delayable g_hist_work;
static struct log_read_cursor g_hist_cursor;
static bool g_sync_active;

static struct k_work_delayable g_adv_slow_work;
static struct k_work_delayable g_adv_restart_work;

/* Screen-driven only. Keep controller requests off the sampling/alarm thread. */
#define RSSI_REFRESH_MS   2000LL
#define PEER_LINK_HOLD_MS 65000LL /* > 2.5x Camping Hub 25 s GATT poll cycle */
static struct k_work g_rssi_work;
static int64_t g_rssi_next_ms;
static int64_t g_rssi_expire_ms;
static uint8_t g_signal_bars;
static int64_t g_last_peer_active_ms;
static uint8_t g_last_peer_bars;

static void mark_peer_activity_locked(bool *trigger_rssi)
{
	g_last_peer_active_ms = k_uptime_get();
	if (trigger_rssi != NULL) {
		*trigger_rssi = (g_conn != NULL && g_signal_bars == 0U);
	}
}

/* Safe reference-counted connection getter (prevents use-after-unref on disconnect, P0-5) */
static struct bt_conn *ble_get_conn_ref(bool *notify_flag_ptr)
{
	struct bt_conn *c = NULL;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	if (g_conn != NULL && (notify_flag_ptr == NULL || *notify_flag_ptr)) {
		c = bt_conn_ref(g_conn);
	}
	k_mutex_unlock(&g_ble_mutex);
	return c;
}

static ssize_t read_telemetry(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			      void *buf, uint16_t len, uint16_t offset)
{
	uint8_t copy[20];
	bool need_rssi = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	memcpy(copy, g_tel_wire, sizeof(copy));
	mark_peer_activity_locked(&need_rssi);
	k_mutex_unlock(&g_ble_mutex);

	if (need_rssi) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}
	return bt_gatt_attr_read(conn, attr, buf, len, offset, copy, sizeof(copy));
}

static ssize_t read_diag(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			 void *buf, uint16_t len, uint16_t offset)
{
	uint8_t copy[20];
	bool need_rssi = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	memcpy(copy, g_diag_wire, sizeof(copy));
	mark_peer_activity_locked(&need_rssi);
	k_mutex_unlock(&g_ble_mutex);

	if (need_rssi) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}
	return bt_gatt_attr_read(conn, attr, buf, len, offset, copy, sizeof(copy));
}

static void tel_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	bool need_rssi = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	g_tel_notify_en = (value == BT_GATT_CCC_NOTIFY);
	if (g_tel_notify_en) {
		mark_peer_activity_locked(&need_rssi);
	}
	k_mutex_unlock(&g_ble_mutex);
	if (need_rssi) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}
}

static void ctrl_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	bool need_rssi = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	g_ctrl_notify_en = (value == BT_GATT_CCC_NOTIFY);
	if (g_ctrl_notify_en) {
		mark_peer_activity_locked(&need_rssi);
	}
	k_mutex_unlock(&g_ble_mutex);
	if (need_rssi) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}
}

static void hist_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	bool need_rssi = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	g_hist_notify_en = (value == BT_GATT_CCC_NOTIFY);
	if (g_hist_notify_en) {
		mark_peer_activity_locked(&need_rssi);
	} else {
		g_sync_active = false;
		g_hist_cursor.active = false;
	}
	k_mutex_unlock(&g_ble_mutex);
	if (need_rssi) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}
}

static ssize_t write_control(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			     const void *buf, uint16_t len, uint16_t offset, uint8_t flags);

BT_GATT_SERVICE_DEFINE(co_mon_svc,
	BT_GATT_PRIMARY_SERVICE(&g_uuid_svc),          /* attrs[0] */
	BT_GATT_CHARACTERISTIC(&g_uuid_tel.uuid,       /* attrs[1] decl, attrs[2] val */
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ,
			       read_telemetry, NULL, NULL),
	BT_GATT_CCC(tel_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),  /* attrs[3] */
	BT_GATT_CHARACTERISTIC(&g_uuid_ctrl.uuid,      /* attrs[4] decl, attrs[5] val */
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_WRITE,
			       NULL, write_control, NULL),
	BT_GATT_CCC(ctrl_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE), /* attrs[6] */
	BT_GATT_CHARACTERISTIC(&g_uuid_hist.uuid,      /* attrs[7] decl, attrs[8] val */
			       BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_NONE,
			       NULL, NULL, NULL),
	BT_GATT_CCC(hist_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE), /* attrs[9] */
	BT_GATT_CHARACTERISTIC(&g_uuid_diag.uuid,      /* attrs[10] decl, attrs[11] val */
			       BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ,
			       read_diag, NULL, NULL),
);

/*
 * GATT write handler only validates length and enqueues to main loop (P0-6).
 * Zero blocking I2C, SAADC, flash erase, or alarm calls on the BT RX thread!
 */
static ssize_t write_control(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			     const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(flags);

	if (offset != 0U || len < 1U || len > 16U) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	bool need_rssi = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	mark_peer_activity_locked(&need_rssi);
	k_mutex_unlock(&g_ble_mutex);
	if (need_rssi) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}

	const uint8_t *raw = (const uint8_t *)buf;
	struct ble_ctrl_req req = {
		.cmd = raw[0],
		.arg_len = (uint8_t)(len - 1U),
	};

	if (req.arg_len > 0U) {
		memcpy(req.args, &raw[1], req.arg_len);
	}

	if (!g_enqueue_cb || g_enqueue_cb(&req) != 0) {
		ble_svc_send_ctrl_result(req.cmd, CTRL_ERR_BUSY, 0U);
	}
	return len;
}

void ble_svc_send_ctrl_result(uint8_t cmd, uint8_t status, uint16_t detail)
{
	struct bt_conn *c = ble_get_conn_ref(&g_ctrl_notify_en);

	if (!c) {
		return;
	}
	uint8_t resp[4] = {
		cmd,
		status,
		(uint8_t)(detail & 0xFFU),
		(uint8_t)((detail >> 8) & 0xFFU),
	};
	int err = bt_gatt_notify(c, &co_mon_svc.attrs[5], resp, sizeof(resp));

	if (err != 0) {
		LOG_WRN("Ctrl notify failed (cmd=0x%02x err=%d)", cmd, err);
	}
	bt_conn_unref(c);
}

static int start_adv_internal(bool fast)
{
	uint8_t mfg_copy[10];

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	if (g_conn != NULL) {
		k_mutex_unlock(&g_ble_mutex);
		return 0;
	}
	memcpy(mfg_copy, g_mfg_data, sizeof(mfg_copy));
	k_mutex_unlock(&g_ble_mutex);

	(void)bt_le_adv_stop();

	struct bt_le_adv_param param = BT_LE_ADV_PARAM_INIT(
		BT_LE_ADV_OPT_CONN,
		fast ? BT_GAP_ADV_FAST_INT_MIN_2 : 0x0640,
		fast ? BT_GAP_ADV_FAST_INT_MAX_2 : 0x06A0,
		NULL);

	const struct bt_data ad[] = {
		BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
		BT_DATA(BT_DATA_MANUFACTURER_DATA, mfg_copy, sizeof(mfg_copy)),
		BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
	};
	const struct bt_data sd[] = {
		BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_CO_SVC_VAL),
	};

	int err = bt_le_adv_start(&param, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	if (err != 0 && err != -EALREADY) {
		LOG_WRN("BLE adv start failed (%d)", err);
		g_adv_active = false;
	} else {
		g_adv_active = true;
		g_adv_fast = fast;
		g_adv_restart_needed = false;
		g_adv_retry_count = 0U;
		g_last_adv_upd_ms = k_uptime_get();
		err = 0;
	}
	k_mutex_unlock(&g_ble_mutex);

	if (err == 0 && fast) {
		k_work_reschedule(&g_adv_slow_work, K_SECONDS(60));
	}
	return err;
}

static void adv_slow_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!ble_svc_is_connected() && g_adv_fast) {
		if (start_adv_internal(false) != 0) {
			k_mutex_lock(&g_ble_mutex, K_FOREVER);
			g_adv_restart_needed = true;
			k_mutex_unlock(&g_ble_mutex);
			k_work_reschedule(&g_adv_restart_work, K_MSEC(500));
		}
	}
}

static void adv_restart_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (ble_svc_is_connected()) {
		return;
	}
	if (start_adv_internal(false) != 0) {
		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		g_adv_restart_needed = true;
		uint8_t tries = g_adv_retry_count;
		if (g_adv_retry_count < 10U) {
			g_adv_retry_count++;
		}
		k_mutex_unlock(&g_ble_mutex);

		uint32_t delay_ms = (tries < 3U) ? 250U : ((tries < 6U) ? 500U : 1000U);
		k_work_reschedule(&g_adv_restart_work, K_MSEC(delay_ms));
	}
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (err != 0U) {
		LOG_WRN("BLE connect failed (err %u)", err);
		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		g_adv_active = false;
		g_adv_restart_needed = true;
		k_mutex_unlock(&g_ble_mutex);
		k_work_reschedule(&g_adv_restart_work, K_MSEC(250));
		return;
	}
	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	if (g_conn) {
		bt_conn_unref(g_conn);
	}
	g_conn = bt_conn_ref(conn);
	g_signal_bars = 0U;
	g_rssi_next_ms = 0;
	g_adv_active = false;
	g_adv_restart_needed = false;
	g_sync_active = false;
	g_hist_cursor.active = false;
	k_mutex_unlock(&g_ble_mutex);

	k_work_cancel_delayable(&g_adv_slow_work);
	k_work_cancel_delayable(&g_adv_restart_work);
	/* Sample RSSI promptly during short Hub GATT polls before disconnect */
	(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	LOG_INF("BLE connected (MTU=%u)", bt_gatt_get_mtu(conn));
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(conn);
	LOG_INF("BLE disconnected (reason 0x%02x)", reason);

	struct bt_conn *old_conn = NULL;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	old_conn = g_conn;
	g_conn = NULL;
	g_signal_bars = 0U;
	g_tel_notify_en = false;
	g_ctrl_notify_en = false;
	g_hist_notify_en = false;
	g_sync_active = false;
	g_hist_cursor.active = false;
	g_adv_active = false;
	g_adv_restart_needed = true;
	g_adv_retry_count = 0U;
	k_mutex_unlock(&g_ble_mutex);

	if (old_conn) {
		bt_conn_unref(old_conn);
	}
	k_work_cancel_delayable(&g_hist_work);
	/* Fallback schedule; .recycled fires immediately once conn refcount hits 0 */
	k_work_reschedule(&g_adv_restart_work, K_MSEC(300));
}

static void recycled(void)
{
	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	bool need = g_adv_restart_needed && (g_conn == NULL);
	k_mutex_unlock(&g_ble_mutex);

	if (need) {
		k_work_reschedule(&g_adv_restart_work, K_NO_WAIT);
	}
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = recycled,
};

static uint8_t read_signal_bars(struct bt_conn *conn)
{
	uint16_t handle;
	struct net_buf *rsp = NULL;
	uint8_t bars = 0U;

	if (bt_hci_get_conn_handle(conn, &handle) != 0) {
		return 0U;
	}
	struct net_buf *cmd = bt_hci_cmd_alloc(K_NO_WAIT);
	if (!cmd) {
		return 0U;
	}
	struct bt_hci_cp_read_rssi *cp = net_buf_add(cmd, sizeof(*cp));
	cp->handle = sys_cpu_to_le16(handle);
	if (bt_hci_cmd_send_sync(BT_HCI_OP_READ_RSSI, cmd, &rsp) != 0) {
		return 0U;
	}
	if (rsp->len >= sizeof(struct bt_hci_rp_read_rssi)) {
		const struct bt_hci_rp_read_rssi *rp = (const void *)rsp->data;

		/* Ignore unavailable (127) and out-of-range LE RSSI values. */
		if (!rp->status && sys_le16_to_cpu(rp->handle) == handle &&
		    rp->rssi >= -127 && rp->rssi <= 20) {
			bars = rp->rssi >= -60 ? 3U : (rp->rssi >= -80 ? 2U : 1U);
		}
	}
	net_buf_unref(rsp);
	return bars;
}

static void rssi_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	struct bt_conn *conn = ble_get_conn_ref(NULL);

	if (conn) {
		uint8_t bars = read_signal_bars(conn);

		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		if (conn == g_conn && bars > 0U) {
			g_signal_bars = bars;
			g_rssi_expire_ms = k_uptime_get() + 2 * RSSI_REFRESH_MS;
			g_last_peer_bars = bars;
		}
		k_mutex_unlock(&g_ble_mutex);
		bt_conn_unref(conn);
	}
}

uint8_t ble_svc_signal_bars(void)
{
	int64_t now = k_uptime_get();

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	bool linked_recent = (g_last_peer_active_ms > 0) &&
			     ((now - g_last_peer_active_ms) < PEER_LINK_HOLD_MS);
	bool refresh = (g_conn != NULL) && (now >= g_rssi_next_ms);
	uint8_t bars = 0U;

	if (g_conn != NULL && now < g_rssi_expire_ms && g_signal_bars > 0U) {
		bars = g_signal_bars;
	} else if (linked_recent) {
		bars = g_last_peer_bars;
	}
	if (refresh) {
		g_rssi_next_ms = now + RSSI_REFRESH_MS;
	}
	k_mutex_unlock(&g_ble_mutex);

	if (refresh) {
		(void)k_work_submit_to_queue(&g_hist_wq, &g_rssi_work);
	}
	return bars;
}

/*
 * O(1)-per-record cursor streamer on dedicated low-priority workqueue (P1-5).
 * Packet format: [u8 flags (bit0=EOF, bit1=ERR), u8 rec_count, rec[0..rec_count-1] (16 B each)]
 */
static void hist_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	struct bt_conn *c = ble_get_conn_ref(&g_hist_notify_en);
	bool active = false;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	active = g_sync_active;
	k_mutex_unlock(&g_ble_mutex);

	if (!active || !c) {
		if (c) {
			bt_conn_unref(c);
		}
		return;
	}

	uint16_t mtu = bt_gatt_get_mtu(c);
	uint16_t max_payload = (mtu > 3U) ? (mtu - 3U) : 20U;
	size_t max_recs = (max_payload >= 18U) ? ((max_payload - 2U) / sizeof(struct co_log_record)) : 1U;
	if (max_recs > 12U) {
		max_recs = 12U;
	}

	struct co_log_record recs[12];
	size_t got = 0U;
	bool eof = false;

	int err = storage_cursor_next(&g_hist_cursor, recs, max_recs, &got, &eof);

	uint8_t pkt[2 + 12 * sizeof(struct co_log_record)];
	size_t pkt_len = 2U;

	if (err != 0) {
		/* Explicit error flag bit1 so client does NOT confuse read failure with EOF (P1-4) */
		pkt[0] = 0x03U; /* EOF | ERR */
		pkt[1] = 0U;
		(void)bt_gatt_notify(c, &co_mon_svc.attrs[8], pkt, pkt_len);
		bt_conn_unref(c);
		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		g_sync_active = false;
		k_mutex_unlock(&g_ble_mutex);
		return;
	}

	pkt[0] = eof ? 0x01U : 0x00U;
	pkt[1] = (uint8_t)got;
	for (size_t i = 0; i < got; i++) {
		uint8_t *p = &pkt[2 + i * 16U];
		sys_put_le32(recs[i].seq, &p[0]);
		sys_put_le32(recs[i].ts_s, &p[4]);
		sys_put_le16((uint16_t)recs[i].co_ppm_x10, &p[8]);
		sys_put_le16((uint16_t)recs[i].temp_c_x100, &p[10]);
		sys_put_le16(recs[i].rh_x100, &p[12]);
		sys_put_le16(recs[i].vbat_mv, &p[14]);
	}
	pkt_len = 2U + got * 16U;

	int nerr = bt_gatt_notify(c, &co_mon_svc.attrs[8], pkt, pkt_len);
	bt_conn_unref(c);

	if (nerr == -ENOMEM || nerr == -ENOBUFS) {
		/* Roll back cursor slightly? Re-seek by sequence on retry if got > 0 */
		if (got > 0U) {
			(void)storage_cursor_open(&g_hist_cursor, recs[0].seq);
		}
		k_work_reschedule_for_queue(&g_hist_wq, &g_hist_work, K_MSEC(40));
		return;
	}
	if (nerr != 0) {
		LOG_WRN("History notify failed (%d)", nerr);
		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		g_sync_active = false;
		k_mutex_unlock(&g_ble_mutex);
		return;
	}

	if (eof) {
		k_mutex_lock(&g_ble_mutex, K_FOREVER);
		g_sync_active = false;
		k_mutex_unlock(&g_ble_mutex);
		LOG_INF("BLE history sync complete");
	} else {
		k_work_reschedule_for_queue(&g_hist_wq, &g_hist_work, K_MSEC(15));
	}
}

int ble_svc_init(ble_ctrl_enqueue_cb_t enqueue_cb, uint16_t reset_reason)
{
	g_enqueue_cb = enqueue_cb;
	g_reset_reason = reset_reason;
	g_mfg_data[0] = 0xFFU;
	g_mfg_data[1] = 0xFFU;

	k_work_queue_init(&g_hist_wq);
	k_work_queue_start(&g_hist_wq, g_hist_wq_stack, K_THREAD_STACK_SIZEOF(g_hist_wq_stack),
			   K_LOWEST_APPLICATION_THREAD_PRIO, NULL);
	k_work_init_delayable(&g_hist_work, hist_work_handler);
	k_work_init(&g_rssi_work, rssi_work_handler);
	k_work_init_delayable(&g_adv_slow_work, adv_slow_work_handler);
	k_work_init_delayable(&g_adv_restart_work, adv_restart_work_handler);

	int err = bt_enable(NULL);

	if (err != 0) {
		LOG_ERR("Bluetooth init failed (%d)", err);
		return err;
	}
	g_bt_enabled = true;

	err = start_adv_internal(true);
	if (err != 0) {
		LOG_ERR("Initial BLE adv failed (%d)", err);
		return err;
	}
	LOG_INF("BLE peripheral active as '%s'", CONFIG_BT_DEVICE_NAME);
	return 0;
}

bool ble_svc_is_connected(void)
{
	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	bool conn = (g_conn != NULL);
	k_mutex_unlock(&g_ble_mutex);
	return conn;
}

bool ble_svc_is_linked(void)
{
	int64_t now = k_uptime_get();

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	bool linked = (g_conn != NULL) ||
		      (g_last_peer_active_ms > 0 &&
		       (now - g_last_peer_active_ms) < PEER_LINK_HOLD_MS);
	k_mutex_unlock(&g_ble_mutex);
	return linked;
}

bool ble_svc_is_healthy(void)
{
	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	bool ok = g_bt_enabled && (g_conn != NULL || g_adv_active);
	k_mutex_unlock(&g_ble_mutex);
	return ok;
}

void ble_svc_boost_advertising(void)
{
	if (!ble_svc_is_connected()) {
		if (start_adv_internal(true) != 0) {
			k_mutex_lock(&g_ble_mutex, K_FOREVER);
			g_adv_restart_needed = true;
			k_mutex_unlock(&g_ble_mutex);
			k_work_reschedule(&g_adv_restart_work, K_MSEC(250));
		}
	}
}

void ble_svc_update(const struct co_telemetry *tel, const struct co_cal_config *cfg)
{
	uint8_t tel_buf[20];
	uint8_t diag_buf[20];
	uint8_t mfg_buf[10];

	sys_put_le32(tel->uptime_s, &tel_buf[0]);
	sys_put_le16((uint16_t)tel->co_ppm_x10, &tel_buf[4]);
	sys_put_le16((uint16_t)tel->temp_c_x100, &tel_buf[6]);
	sys_put_le16(tel->rh_x100, &tel_buf[8]);
	sys_put_le16(tel->vbat_mv, &tel_buf[10]);
	sys_put_le16(tel->co_vout_mv, &tel_buf[12]);
	sys_put_le16(tel->afe_vdd_mv, &tel_buf[14]);
	tel_buf[16] = (uint8_t)((tel->meas_state & 0x0FU) | ((tel->alarm_state & 0x0FU) << 4));
	tel_buf[17] = tel->flags;
	tel_buf[18] = tel->fault_mask;
	tel_buf[19] = (uint8_t)((CO_MON_PROTO_VER & 0x0FU) | ((tel->gain_idx & 0x0FU) << 4));

	uint32_t aging_h_x10 = cfg->aging_seconds / 360UL;
	if (aging_h_x10 > 65535UL) {
		aging_h_x10 = 65535UL;
	}
	sys_put_le32(storage_log_get_count(), &diag_buf[0]);
	sys_put_le32(storage_log_get_newest_seq(), &diag_buf[4]);
	sys_put_le16((uint16_t)aging_h_x10, &diag_buf[8]);
	sys_put_le16(cfg->zero_ratio_x10000, &diag_buf[10]);
	sys_put_le16(cfg->span_uv_per_ppm_x10, &diag_buf[12]);
	sys_put_le16(cfg->prewarn_ppm, &diag_buf[14]);
	sys_put_le16(cfg->alarm_ppm, &diag_buf[16]);
	sys_put_le16(g_reset_reason, &diag_buf[18]);

	mfg_buf[0] = 0xFFU;
	mfg_buf[1] = 0xFFU;
	mfg_buf[2] = CO_MON_PROTO_VER;
	sys_put_le16((uint16_t)tel->co_ppm_x10, &mfg_buf[3]);
	sys_put_le16(tel->vbat_mv, &mfg_buf[5]);
	mfg_buf[7] = tel_buf[16];
	mfg_buf[8] = tel->flags;
	mfg_buf[9] = tel->fault_mask;

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	memcpy(g_tel_wire, tel_buf, sizeof(tel_buf));
	memcpy(g_diag_wire, diag_buf, sizeof(diag_buf));
	memcpy(g_mfg_data, mfg_buf, sizeof(mfg_buf));
	bool connected = (g_conn != NULL);
	bool adv_live = g_adv_active;
	k_mutex_unlock(&g_ble_mutex);

	if (connected) {
		struct bt_conn *c = ble_get_conn_ref(&g_tel_notify_en);
		if (c) {
			int err = bt_gatt_notify(c, &co_mon_svc.attrs[2], tel_buf, sizeof(tel_buf));
			if (err != 0 && err != -ENOMEM) {
				LOG_WRN("Telemetry notify err=%d", err);
			}
			bt_conn_unref(c);
		}
	} else if (adv_live) {
		/* Refresh live manufacturer beacon every 4 s or on state change (P1-10) */
		int64_t now = k_uptime_get();
		if (tel_buf[16] != g_last_adv_state_byte || (now - g_last_adv_upd_ms) >= 4000LL) {
			const struct bt_data ad[] = {
				BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
				BT_DATA(BT_DATA_MANUFACTURER_DATA, mfg_buf, sizeof(mfg_buf)),
				BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
			};
			const struct bt_data sd[] = {
				BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_CO_SVC_VAL),
			};
			if (bt_le_adv_update_data(ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd)) == 0) {
				g_last_adv_upd_ms = now;
				g_last_adv_state_byte = tel_buf[16];
			}
		}
	} else if (g_bt_enabled) {
		/* Self-heal if advertising was ever dropped after disconnect */
		k_work_schedule(&g_adv_restart_work, K_MSEC(500));
	}
}

int ble_svc_start_log_sync(uint32_t from_seq)
{
	struct bt_conn *c = ble_get_conn_ref(&g_hist_notify_en);

	if (!c) {
		return -ENOTCONN;
	}
	bt_conn_unref(c);

	int err = storage_cursor_open(&g_hist_cursor, from_seq);
	if (err != 0) {
		return err;
	}

	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	g_sync_active = true;
	k_mutex_unlock(&g_ble_mutex);

	k_work_reschedule_for_queue(&g_hist_wq, &g_hist_work, K_MSEC(20));
	return 0;
}

void ble_svc_stop_log_sync(void)
{
	k_mutex_lock(&g_ble_mutex, K_FOREVER);
	g_sync_active = false;
	g_hist_cursor.active = false;
	k_mutex_unlock(&g_ble_mutex);
	k_work_cancel_delayable(&g_hist_work);
}
