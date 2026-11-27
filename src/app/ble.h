#pragma once

#include <zephyr/bluetooth/conn.h>
#include <zephyr/sys/atomic.h>

extern atomic_t stream_generation;
extern atomic_t emg_subscribed;

int app_bt_init();
void app_bt_ad_start();

void bt_log_link(struct bt_conn *conn);
void bt_log_link_rssi(struct bt_conn *conn);

void set_streaming(bool enabled);