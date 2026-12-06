#include "ble.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/att.h>
// #include <zephyr/drivers/gpio.h>
// #include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/data/json.h>
#include <zephyr/logging/log.h>
#if defined(CONFIG_MCUMGR_TRANSPORT_BT)
#include <zephyr/mgmt/mcumgr/transport/smp_bt.h>
#endif
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>

LOG_MODULE_REGISTER(ble, LOG_LEVEL_INF);

#define BT_NAME     CONFIG_BT_DEVICE_NAME
#define BT_NAME_LEN (sizeof(BT_NAME) - 1U)

static void bt_connected(struct bt_conn *conn, uint8_t err);
static void bt_advertise(struct k_work *work);
static void bt_disconnected(struct bt_conn *conn, uint8_t reason);
static void bt_recycled(void);
static void bt_link_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *info);
static void bt_link_data_len_updated(struct bt_conn *conn, struct bt_conn_le_data_len_info *info);
static void bt_link_params_updated(struct bt_conn *conn,
    uint16_t interval,
    uint16_t latency,
    uint16_t timeout);
static void bt_link_negotiate(struct k_work *work);
static void bt_link_update_data_len(struct bt_conn *conn, void *user_data);
static void bt_mtu_exchange_cb(struct bt_conn *conn,
    uint8_t err,
    struct bt_gatt_exchange_params *params);

K_WORK_DELAYABLE_DEFINE(bt_link_negotiate_work, bt_link_negotiate);
K_WORK_DELAYABLE_DEFINE(bt_advertise_work, bt_advertise);

/* 定义 bt 回调函数*/
BT_CONN_CB_DEFINE(bt_conn_callbacks) = {
    .connected           = bt_connected,
    .disconnected        = bt_disconnected,
    .recycled            = bt_recycled,
    .le_phy_updated      = bt_link_phy_updated,
    .le_data_len_updated = bt_link_data_len_updated,
    .le_param_updated    = bt_link_params_updated,
};

// clang-format off
/* 定义蓝牙广播数据 */
static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS,      (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xde,    0xfa),
	BT_DATA(BT_DATA_NAME_COMPLETE,    BT_NAME, BT_NAME_LEN),
};
static const struct bt_data sd[] = {
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xde, 0xfa),
#if defined(CONFIG_MCUMGR_TRANSPORT_BT)
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, SMP_BT_SVC_UUID_VAL),
#endif
};
// clang-format on

static atomic_t ble_connected; /* 蓝牙连接标志 */

atomic_val_t hal_bt_get_is_connected(void){
	return atomic_get(&ble_connected);
}

__attribute__((weak)) void user_bt_connected_cb(void){

}

__attribute__((weak)) void user_bt_disconnected_cb(void){
	
}

static struct bt_gatt_exchange_params bt_mtu_params = {
    .func = bt_mtu_exchange_cb,
};

static void bt_mtu_exchange_cb(struct bt_conn *conn,
    uint8_t err,
    struct bt_gatt_exchange_params *params) {
	ARG_UNUSED(params);
	LOG_INF("MTU exchange %s: ATT MTU=%u", err == 0U ? "ok" : "failed", bt_gatt_get_mtu(conn));
}

static void bt_advertise(struct k_work *work) {
	struct k_work_delayable *restart = k_work_delayable_from_work(work);

	/* 如果已经连接 */
	if (atomic_get(&ble_connected)) {
		LOG_INF("already connected");
		return;
	}

	/* 启动广播 */
	int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
	if (err == 0) {
		LOG_INF("advertising as %s", BT_NAME);
	} else if (err != -EALREADY) {
		int delay_s = 1;
		LOG_WRN("advertising start failed (%d); retrying after: %d", err, delay_s);
		/* 出错后1秒后重试 */
		k_work_schedule(restart, K_SECONDS(delay_s));
	}
}

static void bt_connected(struct bt_conn *conn, uint8_t err) {
	int ret;

	if (err != 0U) {
		LOG_ERR("connection failed (0x%02x)", err);
		return;
	}

	atomic_set(&ble_connected, 1);
	LOG_INF("connected");

	/* 调整 Link Layer （数据链路层）的数据包大小 */
	k_work_reschedule(&bt_link_negotiate_work, K_MSEC(500));

	/* ATT/GATT 层（应用层），减少应用/GATT 分包 */
	/* 连接后发起 ATT MTU 交换，为 421 字节的 FAD3 通知预留空间。 */
	ret = bt_gatt_exchange_mtu(conn, &bt_mtu_params);
	if (ret != 0) {
		LOG_WRN("MTU exchange request failed (%d)", ret);
	}

	ret = bt_conn_le_param_update(conn, BT_LE_CONN_PARAM(
		BT_GAP_US_TO_CONN_INTERVAL(7500),
		BT_GAP_US_TO_CONN_INTERVAL(15000),
		0,
		BT_GAP_MS_TO_CONN_TIMEOUT(3000)));
	if (ret != 0) {
		LOG_WRN("connection parameter update request failed (%d)", ret);
	}
}

/* 蓝牙断线回调 */
static void bt_disconnected(struct bt_conn *conn, uint8_t reason) {
	ARG_UNUSED(conn);

	atomic_clear(&ble_connected);

	k_work_cancel_delayable(&bt_link_negotiate_work);
	LOG_INF("Disconnected (0x%02x)", reason);

	/* 连接槽此时可能尚未真正释放，稍微等待再广播 */
	k_work_schedule(&bt_advertise_work, K_MSEC(100));
}

/* 蓝牙连接槽完全释放后的回调 */
static void bt_recycled(void) {
	/* 重新开始广播 */
	k_work_reschedule(&bt_advertise_work, K_NO_WAIT);
}

static void bt_link_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *info) {
	ARG_UNUSED(info);
	bt_log_link(conn);
}

static void bt_link_data_len_updated(struct bt_conn *conn, struct bt_conn_le_data_len_info *info) {
	ARG_UNUSED(info);
	bt_log_link(conn);
}

static void bt_link_params_updated(struct bt_conn *conn,
    uint16_t interval,
    uint16_t latency,
    uint16_t timeout)
{
	LOG_WRN("bt_link_params_updated interval:%d latency:%d timeout:%d", interval, latency, timeout);
	
	ARG_UNUSED(interval);
	ARG_UNUSED(latency);
	ARG_UNUSED(timeout);

	// bt_log_link(conn);
}

static void bt_link_negotiate(struct k_work *work) {
	ARG_UNUSED(work);

	/* 查询所有已连接的 BLE 设备，并对每个连接尝试更新 Data Length */
	bt_conn_foreach(BT_CONN_TYPE_LE, bt_link_update_data_len, NULL);
}

static void bt_link_update_data_len(struct bt_conn *conn, void *user_data) {
	struct bt_conn_info info;

	ARG_UNUSED(user_data);

	/* 确认连接有效且处于已连接状态 */
	if (bt_conn_get_info(conn, &info) != 0 || info.state != BT_CONN_STATE_CONNECTED) {
		return;
	}

	bt_log_link(conn);
	bt_log_link_rssi(conn);

	/* 检查对端 DLE 是否已经启用，如果发送侧最大长度已达到 251 字节，就不重复协商 */
	if (info.le.data_len != NULL && info.le.data_len->tx_max_len >= 251) {
		return;
	}

	/* 发起协商 */
	int err = bt_conn_le_data_len_update(conn, BT_LE_DATA_LEN_PARAM_MAX);
	if (err != 0 && err != -EALREADY) {
		LOG_WRN("Data length update failed (%d)", err);
	}
}

void bt_log_link(struct bt_conn *conn) {
	struct bt_conn_info info;

	if (bt_conn_get_info(conn, &info) != 0 || info.le.phy == NULL || info.le.data_len == NULL) {
		return;
	}

	LOG_INF("BLE link: interval=%uus latency=%u TX PHY=%u RX PHY=%u LL TX=%u RX=%u MTU=%u",
	    info.le.interval_us,
	    info.le.latency,
	    info.le.phy->tx_phy,
	    info.le.phy->rx_phy,
	    info.le.data_len->tx_max_len,
	    info.le.data_len->rx_max_len,
	    bt_gatt_get_mtu(conn));
}

void bt_log_link_rssi(struct bt_conn *conn) {
	uint16_t handle;
	struct net_buf *cmd;
	struct net_buf *response;
	struct bt_hci_cp_read_rssi *request;

	if (bt_hci_get_conn_handle(conn, &handle) != 0) {
		return;
	}
	cmd = bt_hci_cmd_alloc(K_NO_WAIT);
	if (cmd == NULL) {
		return;
	}
	request         = net_buf_add(cmd, sizeof(*request));
	request->handle = sys_cpu_to_le16(handle);

	int err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_RSSI, cmd, &response);

	if (err == 0) {
		const struct bt_hci_rp_read_rssi *rssi = (const void *)response->data;

		LOG_INF("BLE link RSSI: %d dBm", (int)rssi->rssi);
		net_buf_unref(response);
	} else {
		LOG_WRN("BLE link RSSI read failed (%d)", err);
	}
}

int app_bt_init(){
	int err = -1;

	err = bt_enable(NULL);
	if (err != 0) {
		LOG_ERR("init failed (%d)", err);
		return err;
	}

	return 0;
}

void app_bt_ad_start() {
	k_work_schedule(&bt_advertise_work, K_NO_WAIT);
}