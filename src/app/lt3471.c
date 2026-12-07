#include "lt3471.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/att.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/data/json.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#if defined(CONFIG_MCUMGR_TRANSPORT_BT)
#include <zephyr/mgmt/mcumgr/transport/smp_bt.h>
#endif

#include <stdio.h>
#include <string.h>

LOG_MODULE_REGISTER(lt3471, LOG_LEVEL_INF);

static const struct gpio_dt_spec lt3471_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), lt3471_en_gpios);

int hal_lt3471_init(){
	int err = -1;

    if (!gpio_is_ready_dt(&lt3471_en)) {
		LOG_ERR("GPIO is not ready");
		return -ENODEV;
	}

    err = gpio_pin_configure_dt(&lt3471_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("GPIO configuration failed (%d)", err);
		return err;
	}

    err = gpio_pin_set_dt(&lt3471_en, 1);
	if (err != 0) {
		LOG_ERR("LT3471 enable failed (%d)", err);
		return err;
	}
	k_sleep(K_MSEC(LT3471_STARTUP_DELAY_MS));

    return 0;
}

int hal_lt3471_enable(){
	int err = -1;

    err = gpio_pin_set_dt(&lt3471_en, 1);
	if (err != 0) {
		LOG_ERR("LT3471 enable failed (%d)", err);
		return err;
	}
    return 0;
}

int hal_lt3471_disable(){
	int err = -1;

    err = gpio_pin_set_dt(&lt3471_en, 0);
	if (err != 0) {
		LOG_ERR("LT3471 enable failed (%d)", err);
		return err;
	}
    return 0;
}