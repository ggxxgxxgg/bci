/* SPDX-License-Identifier: Apache-2.0 */
#include "example.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

int rhs2116_example_run(const rhs2116_handle_t *handle)
{
	const uint8_t channel = 0;
	int err = rhs2116_init(handle);

	if (err != 0) {
		return err;
	}

	for (;;) {
		rhs2116_sample_t sample;

		err = rhs2116_convert(handle, channel, RHS2116_FLAG_DC, &sample);
		if (err != 0) {
			return err;
		}

		printk("CH%u: AC raw=%u (%d nV), DC raw=%u (%d uV)\n",
		       (unsigned int)channel, (unsigned int)sample.ac,
		       rhs2116_ac_nanovolts(sample.ac, false), (unsigned int)sample.dc,
		       rhs2116_dc_microvolts(sample.dc));
		k_sleep(K_MSEC(250));
	}
}
