#include "hal_ble.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(hal_ble, LOG_LEVEL_DBG);

int hal_bt_init(){
	int err = -1;

	err = bt_enable(NULL);
	if (err != 0) {
		LOG_ERR("init failed (%d)", err);
		return err;
	}

	return 0;
}

int hal_bt_ad_start() {
	extern struct k_work_delayable bt_advertise_work;
	k_work_schedule(&bt_advertise_work, K_NO_WAIT);
	return 0;
}