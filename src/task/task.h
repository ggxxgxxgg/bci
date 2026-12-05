#pragma once

#include <zephyr/sys/atomic.h>

#include "ble.h"
#include "rhs2116.h"

#define BCI_MOCK_RHS2116 1
#define MOCK_SINE_PERIOD_SAMPLES 256U

/* 队列的数据包 */
typedef struct emg_packet {
	atomic_val_t version;
	uint8_t bytes[EMG_PACKET_SIZE];
}emg_packet_t;

extern atomic_t emg_config;
extern atomic_t emg_filter;

int  task_sample_submit_data(const emg_packet_t *packet);
void task_sample_set_running(bool running);
void task_sample_restart(void);
bool task_sample_packet_is_current(atomic_val_t packet_version);

void task_sample_init();

atomic_val_t get_bt_fad3_send_ok_num();
atomic_val_t get_bt_fad3_send_error_num();
atomic_val_t get_bt_fad3_send_completed_num();