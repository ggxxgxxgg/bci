#include "ble.h"
#include "hal/hal.h"
#include "rhs2116.h"
#include "task/task.h"

#include <zephyr/kernel.h>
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
#include <zephyr/mgmt/mcumgr/transport/smp_bt.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	int err = -1;

#if defined(CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION)
	printk("firmware version: %s\n", CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION);
#endif

	err = hal_init();
	if (err != 0) {
		LOG_ERR("hal init failed (%d)", err);
		return err;
	}

#if BCI_MOCK_RHS2116
	LOG_WRN("rhs2116 mock data enabled");
#else
	err = init_rhs2116();
	if (err != 0) {
		LOG_ERR("rhs2116 init failed (%d)", err);
		return err;
	}
#endif
	
	task_sample_init();


	return 0;
}