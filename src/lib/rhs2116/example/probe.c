/* SPDX-License-Identifier: Apache-2.0 */
#include "example.h"

#include <zephyr/sys/printk.h>

int rhs2116_example_run(const rhs2116_handle_t *handle)
{
	rhs2116_info_t info;
	uint32_t ignored;
	/* Prime the chip's SPI interface after power-up. */
	int err = rhs2116_exchange(handle, rhs2116_cmd_read(RHS2116_REG_CHIP_ID, 0), &ignored);

	if (err != 0) {
		return err;
	}

	err = rhs2116_info(handle, &info);

	if (err != 0) {
		return err;
	}

	printk("INTAN RHS2116: chip ID=0x%02x, die revision=%u, channels=%u\n",
	       (unsigned int)info.chip_id, (unsigned int)info.die_revision,
	       (unsigned int)info.channels);
	return 0;
}
