/* SPDX-License-Identifier: Apache-2.0 */
#include "driver_rhs2116_nrfx.h"

#include <errno.h>
#include <nrfx_spim.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/pinctrl/nrf-pinctrl.h>
#include <zephyr/kernel.h>

#define RHS_NODE DT_NODELABEL(rhs2116)
#define RHS_BUS DT_BUS(RHS_NODE)
#define RHS_PINS DT_CHILD(DT_PHANDLE_BY_IDX(RHS_BUS, pinctrl_0, 0), group1)
#define RHS_PSEL(index) DT_PROP_BY_IDX(RHS_PINS, psels, index)
#define RHS_PIN(index) ((RHS_PSEL(index) >> NRF_PIN_POS) & NRF_PIN_MSK)
#define RHS_FUNCTION(index) ((RHS_PSEL(index) >> NRF_FUN_POS) & NRF_FUN_MSK)

BUILD_ASSERT(!IS_ENABLED(CONFIG_SPI), "Application SPIM must have a single owner");
BUILD_ASSERT(RHS_FUNCTION(0) == NRF_FUN_SPIM_MOSI &&
	     RHS_FUNCTION(1) == NRF_FUN_SPIM_MISO &&
	     RHS_FUNCTION(2) == NRF_FUN_SPIM_SCK);
BUILD_ASSERT(DT_PROP(RHS_NODE, spi_max_frequency) <= 25000000);

static nrfx_spim_t rhs_spim = NRFX_SPIM_INSTANCE(DT_REG_ADDR(RHS_BUS));
static const struct gpio_dt_spec rhs_cs =
	GPIO_DT_SPEC_GET_BY_IDX(RHS_BUS, cs_gpios, DT_REG_ADDR_RAW(RHS_NODE));

static int rhs2116_spi_transfer(const void *context, const uint8_t tx[4], uint8_t rx[4])
{
	uint8_t tx_ram[4] = {tx[0], tx[1], tx[2], tx[3]};
	nrfx_spim_xfer_desc_t frame = NRFX_SPIM_XFER_TRX(tx_ram, sizeof(tx_ram), rx, 4);
	int err;
	int cs_err;

	ARG_UNUSED(context);

	err = gpio_pin_set_dt(&rhs_cs, 1);
	if (err != 0) {
		return err;
	}

	k_busy_wait(DIV_ROUND_UP(DT_PROP(RHS_NODE, spi_cs_setup_delay_ns), 1000));
	err = nrfx_spim_xfer(&rhs_spim, &frame, 0);
	k_busy_wait(DIV_ROUND_UP(DT_PROP(RHS_NODE, spi_cs_hold_delay_ns), 1000));
	cs_err = gpio_pin_set_dt(&rhs_cs, 0);

	/* The RHS2116 requires CS high for at least 100 ns between frames. */
	k_busy_wait(1);
	return err != 0 ? err : cs_err;
}

int rhs2116_nrfx_bind(rhs2116_handle_t *handle)
{
	nrfx_spim_config_t cfg = NRFX_SPIM_DEFAULT_CONFIG(
		RHS_PIN(2), RHS_PIN(0), RHS_PIN(1), NRF_SPIM_PIN_NOT_CONNECTED);
	int err;

	if (handle == NULL || (rhs_cs.dt_flags & GPIO_ACTIVE_LOW) == 0) {
		return -EINVAL;
	}
	if (!gpio_is_ready_dt(&rhs_cs)) {
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&rhs_cs, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		return err;
	}

	cfg.frequency = DT_PROP(RHS_NODE, spi_max_frequency);
#if NRF_SPIM_HAS_RXDELAY
	if (DT_NODE_HAS_PROP(RHS_BUS, rx_delay)) {
		cfg.rx_delay = DT_PROP(RHS_BUS, rx_delay);
	}
#endif

	/* Without a completion handler, nrfx waits for EasyDMA in place. */
	err = nrfx_spim_init(&rhs_spim, &cfg, NULL, NULL);
	if (err != 0) {
		return err;
	}

	*handle = (rhs2116_handle_t){.transfer = rhs2116_spi_transfer};
	return 0;
}
