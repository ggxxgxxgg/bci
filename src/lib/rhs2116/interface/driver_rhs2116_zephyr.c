/* SPDX-License-Identifier: Apache-2.0 */
#include "driver_rhs2116_zephyr.h"

#include <errno.h>
#include <zephyr/kernel.h>

static int rhs2116_spi_transfer(const void *context, const uint8_t tx[4], uint8_t rx[4])
{
	const struct spi_dt_spec *spi = context;
	uint8_t tx_ram[4] = {tx[0], tx[1], tx[2], tx[3]};
	struct spi_buf tx_buffer = {.buf = tx_ram, .len = sizeof(tx_ram)};
	struct spi_buf rx_buffer = {.buf = rx, .len = 4};
	const struct spi_buf_set tx_set = {.buffers = &tx_buffer, .count = 1};
	const struct spi_buf_set rx_set = {.buffers = &rx_buffer, .count = 1};
	int err = spi_transceive_dt(spi, &tx_set, &rx_set);

	/* The chip requires CS high for at least 100 ns between frames. */
	k_busy_wait(1);
	return err;
}

int rhs2116_zephyr_bind(rhs2116_handle_t *handle, const struct spi_dt_spec *spi)
{
	if (handle == NULL || spi == NULL ||
	    spi->config.operation != (SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB) ||
	    spi->config.frequency == 0 || spi->config.frequency > 25000000 ||
	    !spi_cs_is_gpio_dt(spi) || (spi->config.cs.gpio.dt_flags & GPIO_ACTIVE_LOW) == 0 ||
	    spi->config.cs.delay < 1) {
		return -EINVAL;
	}
	if (!spi_is_ready_dt(spi)) {
		return -ENODEV;
	}

	*handle = (rhs2116_handle_t){.transfer = rhs2116_spi_transfer, .context = spi};
	return 0;
}
