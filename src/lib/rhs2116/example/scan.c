/* SPDX-License-Identifier: Apache-2.0 */
#include "example.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

int rhs2116_example_run(const rhs2116_handle_t *handle)
{
	rhs2116_sample_t samples[RHS2116_CHANNEL_COUNT];
	int err = rhs2116_init(handle);

	if (err != 0) {
		return err;
	}

	for (;;) {
		err = rhs2116_read_channels(handle, true, samples);
		if (err != 0) {
			return err;
		}

		printk("RHS2116 scan:\n");
		for (unsigned int channel = 0; channel < RHS2116_CHANNEL_COUNT; ++channel) {
			printk("  CH%02u: AC=%u, DC=%u\n", channel,
			       (unsigned int)samples[channel].ac,
			       (unsigned int)samples[channel].dc);
		}
		k_sleep(K_SECONDS(1));
	}
}
