#pragma once

#include <zephyr/bluetooth/conn.h>
#include <zephyr/sys/atomic.h>

int app_bt_init();
void app_bt_ad_start();

void bt_log_link(struct bt_conn *conn);
void bt_log_link_rssi(struct bt_conn *conn);

void set_streaming(bool enabled);

atomic_val_t hal_bt_get_is_connected(void);

void user_bt_connected_cb(void);
void user_bt_disconnected_cb(void);