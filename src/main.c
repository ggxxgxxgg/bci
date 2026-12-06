#include "ble.h"
#include "rhs2116.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/att.h>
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

#include <stdio.h>
#include <string.h>

#include "task/task.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

BUILD_ASSERT(EMG_PACKET_SIZE == 421U, "FAD3 notification must be 421 bytes");

int main(void)
{
#if defined(CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION)
	printk("firmware version: %s\n", CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION);
#endif

#if BCI_MOCK_RHS2116
	LOG_WRN("rhs2116 mock data enabled");
#else
	int err = init_rhs2116();
	if (err != 0) {
		LOG_ERR("rhs2116 init failed (%d)", err);
		return -1;
	}
#endif
	
	// LOG_INF("emg_packet_t size: %d",sizeof(emg_packet_t));
	
	task_sample_init();

	app_bt_init();
	app_bt_ad_start();

	return 0;
}