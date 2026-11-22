/* SPDX-License-Identifier: Apache-2.0 */
#include "driver_rhs2116_zephyr.h"
#include "example.h"

#include <zephyr/sys/printk.h>

static const struct spi_dt_spec rhs_spi = RHS2116_SPI_DT_SPEC_GET(DT_NODELABEL(rhs2116));

int main(void)
{
	rhs2116_handle_t handle;
	int err = rhs2116_zephyr_bind(&handle, &rhs_spi);

	if (err != 0) {
		printk("RHS2116 SPI bind failed (%d)\n", err);
		return err;
	}

	err = rhs2116_example_run(&handle);
	if (err != 0) {
		printk("RHS2116 example failed (%d)\n", err);
	}

	return err;
}
