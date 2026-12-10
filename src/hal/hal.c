#include "hal.h"
#include "hal_lt3471.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(hal, LOG_LEVEL_DBG);

int hal_init(){
	int err = -1;

    err = hal_bt_init();
	if (err != 0) {
		LOG_ERR("ble init failed (%d)", err);
		return err;
	}
    LOG_DBG("ble init success");

	err = hal_bt_ad_start();
	if (err != 0) {
		LOG_ERR("ble ad start (%d)", err);
		return err;
	}
    LOG_DBG("ble init success");

	err = hal_lt3471_init();
	if (err != 0) {
		LOG_ERR("lt3471 init failed (%d)", err);
		return err;
	}
    LOG_DBG("lt3471 init success");

	err = hal_lt3471_enable();
	if (err != 0) {
		LOG_ERR("lt3471 enable failed (%d)", err);
		return err;
	}
	k_sleep(K_MSEC(LT3471_STARTUP_DELAY_MS));
    LOG_DBG("lt3471 enable success");

    LOG_DBG("init success");
	return err;
}