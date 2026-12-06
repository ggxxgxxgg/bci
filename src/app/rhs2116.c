#include "rhs2116.h"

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

#include <errno.h>
#include <stdio.h>
#include <string.h>

LOG_MODULE_REGISTER(rhs2116, LOG_LEVEL_INF);

/* 引脚和有效电平由板级设备树提供。 */
static const struct gpio_dt_spec lt3471_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), lt3471_en_gpios);
static const struct gpio_dt_spec rhs2116_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rhs2116_en_gpios);
static const struct gpio_dt_spec rhs2116_stim_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rhs2116_stim_en_gpios);
rhs2116_handle_t rhs;

/* 先配置电源控制和 SPI，再按板级时序开启 LT3471 与 RHS2116 的 VDD。 */
int init_rhs2116(void)
{
	int err;

	if (!gpio_is_ready_dt(&lt3471_en) || !gpio_is_ready_dt(&rhs2116_en) ||
	    !gpio_is_ready_dt(&rhs2116_stim_en)) {
		LOG_ERR("RHS2116 power or stimulation GPIO is not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&rhs2116_stim_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("RHS2116 STIM_EN GPIO configuration failed (%d)", err);
		return err;
	}
	err = gpio_pin_configure_dt(&lt3471_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("LT3471 EN GPIO configuration failed (%d)", err);
		return err;
	}
	err = gpio_pin_configure_dt(&rhs2116_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("RHS2116 VDD enable GPIO configuration failed (%d)", err);
		return err;
	}
	err = rhs2116_nrfx_bind(&rhs);
	if (err != 0) {
		LOG_ERR("RHS2116 SPI bind failed (%d)", err);
		return err;
	}

	err = gpio_pin_set_dt(&lt3471_en, 1);
	if (err != 0) {
		LOG_ERR("LT3471 enable failed (%d)", err);
		return err;
	}
	k_sleep(K_MSEC(LT3471_STARTUP_DELAY_MS));

	err = gpio_pin_set_dt(&rhs2116_en, 1);
	if (err != 0) {
		LOG_ERR("VDD enable failed (%d)", err);
		return err;
	}
	LOG_INF("VDD enable asserted");
	k_sleep(K_MSEC(10));

	/* 两路电源启动后读取芯片标识并写入初始寄存器，再应用采集参数。 */
	err = rhs2116_init(&rhs);
	if (err != 0) {
		log_rhs2116_rom();
		return err;
	}

	/* 写 adc 直流偏置 */
	err = rhs2116_write_register(&rhs, RHS2116_REG_ADC_BIAS, 0, 0x00c7);
	if (err != 0) {
		LOG_ERR("set adc bias failed (%d)", err);
		return err;
	}

	err = rhs2116_set_filter(EMG_DEFAULT_FILTER);
	if (err != 0) {
		LOG_ERR("startup filter configuration failed (%d)", err);
		return err;
	}

	LOG_INF("startup filter: lb=%d Hz, ub=%d Hz, DSP=%s, DSP cutoff code=%u",
		(int)FIELD_GET(EMG_LOWER_MASK, EMG_DEFAULT_FILTER) - 1,
		(int)FIELD_GET(EMG_UPPER_MASK, EMG_DEFAULT_FILTER) - 1,
		(EMG_DEFAULT_FILTER & EMG_DSP_ENABLE) != 0 ? "on" : "off",
		(unsigned int)FIELD_GET(EMG_DSP_CUTOFF_MASK, EMG_DEFAULT_FILTER));

	LOG_INF("init done");
	return 0;
}

void log_rhs2116_rom(void)
{
	uint32_t commands[5];
	uint32_t replies[ARRAY_SIZE(commands)];

	for (size_t i = 0; i < ARRAY_SIZE(commands); ++i) {
		commands[i] = rhs2116_cmd_read(RHS2116_REG_VENDOR_1 + i, 0);
	}

	int err = rhs2116_execute(&rhs, commands, replies, ARRAY_SIZE(commands));

	if (err != 0) {
		LOG_ERR("RHS2116 SPI ROM read failed (%d)", err);
		return;
	}

	LOG_ERR("RHS2116 ROM 251-255: %08x %08x %08x %08x %08x",
		replies[0], replies[1], replies[2], replies[3], replies[4]);
}

int rhs2116_set_filter(uint32_t filter)
{
	/* Zero-encoded bandwidth fields retain the reference startup settings.
	 * Explicit zero selects the endpoint of the reference lookup table.
	 */
	return rhs2116_configure_filter(&rhs, 
		(int)FIELD_GET(EMG_LOWER_MASK, filter) - 1,
		(int)FIELD_GET(EMG_UPPER_MASK, filter) - 1,
		(filter & EMG_DSP_ENABLE) != 0,
		FIELD_GET(EMG_DSP_CUTOFF_MASK, filter));
}
