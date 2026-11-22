/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVER_RHS2116_ZEPHYR_H
#define DRIVER_RHS2116_ZEPHYR_H

#include <zephyr/drivers/spi.h>
#include "driver_rhs2116.h"

#define RHS2116_SPI_DT_SPEC_GET(node_id) \
	SPI_DT_SPEC_GET(node_id, SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB)

/* The SPI spec must outlive the handle. Requires active-low GPIO CS with
 * at least 1 us of GPIO CS delay. Call from thread context.
 */
int rhs2116_zephyr_bind(rhs2116_handle_t *handle, const struct spi_dt_spec *spi);

#endif
