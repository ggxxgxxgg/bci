/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVER_RHS2116_H
#define DRIVER_RHS2116_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RHS2116_CHANNEL_COUNT 16
#define RHS2116_CHIP_ID 32

enum rhs2116_register {
	RHS2116_REG_ADC_BIAS = 0,
	RHS2116_REG_ADC_FORMAT = 1,
	RHS2116_REG_IMPEDANCE_CONTROL = 2,
	RHS2116_REG_IMPEDANCE_DAC = 3,
	RHS2116_REG_UPPER_BW_1 = 4,
	RHS2116_REG_UPPER_BW_2 = 5,
	RHS2116_REG_LOWER_BW_A = 6,
	RHS2116_REG_LOWER_BW_B = 7,
	RHS2116_REG_AC_POWER = 8,
	RHS2116_REG_FAST_SETTLE = 10,
	RHS2116_REG_LOWER_BW_SELECT = 12,
	RHS2116_REG_STIM_ENABLE_A = 32,
	RHS2116_REG_STIM_ENABLE_B = 33,
	RHS2116_REG_STIM_STEP = 34,
	RHS2116_REG_STIM_BIAS = 35,
	RHS2116_REG_RECOVERY_TARGET = 36,
	RHS2116_REG_RECOVERY_LIMIT = 37,
	RHS2116_REG_DC_POWER = 38,
	RHS2116_REG_COMPLIANCE = 40,
	RHS2116_REG_STIM_ON = 42,
	RHS2116_REG_STIM_POLARITY = 44,
	RHS2116_REG_RECOVERY_SWITCH = 46,
	RHS2116_REG_RECOVERY_ENABLE = 48,
	RHS2116_REG_FAULT_CURRENT = 50,
	RHS2116_REG_NEGATIVE_CURRENT_BASE = 64,
	RHS2116_REG_POSITIVE_CURRENT_BASE = 96,
	RHS2116_REG_VENDOR_1 = 251,
	RHS2116_REG_VENDOR_2 = 252,
	RHS2116_REG_VENDOR_3 = 253,
	RHS2116_REG_REVISION_CHANNELS = 254,
	RHS2116_REG_CHIP_ID = 255,
};

#define RHS2116_FLAG_UPDATE        (UINT32_C(1) << 29)
#define RHS2116_FLAG_CLEAR_MONITOR (UINT32_C(1) << 28)
#define RHS2116_FLAG_DC            (UINT32_C(1) << 27)
#define RHS2116_FLAG_RESET_DSP     (UINT32_C(1) << 26)
#define RHS2116_CONVERT_NEXT       63
#define RHS2116_CMD_CLEAR          UINT32_C(0x6a000000)

typedef struct {
	/* One full-duplex 4-byte frame, MSB first, with an independent CS pulse.
	 * Return 0 on success or a negative errno. Observe datasheet CS timing.
	 */
	int (*transfer)(const void *context, const uint8_t tx[4], uint8_t rx[4]);
	const void *context;
} rhs2116_handle_t;

typedef struct {
	uint8_t chip_id;
	uint8_t die_revision;
	uint8_t channels;
} rhs2116_info_t;

typedef struct {
	uint16_t ac;
	uint16_t dc; /* Zero unless RHS2116_FLAG_DC was requested. */
} rhs2116_sample_t;

/* Serialize all operations to the same chip, including access outside this API.
 * After power-up, call init before sampling. After an I/O error, retry the
 * complete operation, or reinitialize if a configuration write failed.
 */
int rhs2116_init(const rhs2116_handle_t *handle);
int rhs2116_info(const rhs2116_handle_t *handle, rhs2116_info_t *info);
int rhs2116_clear_adc(const rhs2116_handle_t *handle);
int rhs2116_read_register(const rhs2116_handle_t *handle, uint8_t reg,
			  uint32_t flags, uint16_t *value);
int rhs2116_write_register(const rhs2116_handle_t *handle, uint8_t reg,
			   uint32_t flags, uint16_t value);
int rhs2116_convert(const rhs2116_handle_t *handle, uint8_t channel,
		    uint32_t flags, rhs2116_sample_t *sample);
int rhs2116_read_channels(const rhs2116_handle_t *handle, bool include_dc,
			  rhs2116_sample_t samples[RHS2116_CHANNEL_COUNT]);
int rhs2116_read_channels_flags(const rhs2116_handle_t *handle, uint32_t flags,
				rhs2116_sample_t samples[RHS2116_CHANNEL_COUNT]);
/* A cutoff of -1 selects the driver's startup register values. */
int rhs2116_configure_filter(const rhs2116_handle_t *handle, int lower_hz, int upper_hz,
			    bool dsp, uint8_t dsp_cutoff);

/* Command builders. Use flags appropriate to the command and a valid channel. */
uint32_t rhs2116_cmd_read(uint8_t reg, uint32_t flags);
uint32_t rhs2116_cmd_write(uint8_t reg, uint32_t flags, uint16_t value);
uint32_t rhs2116_cmd_convert(uint8_t channel, uint32_t flags);
rhs2116_sample_t rhs2116_decode_sample(uint32_t result, bool include_dc);

/* Exchange one frame. result belongs to the command sent two frames earlier.
 * For continuous sampling, discard the first two replies after starting.
 */
int rhs2116_exchange(const rhs2116_handle_t *handle, uint32_t command, uint32_t *result);

/* Return one aligned result per command, using two ROM reads to drain the
 * pipeline. On error the output may contain a valid prefix.
 */
int rhs2116_execute(const rhs2116_handle_t *handle, const uint32_t *commands,
		    uint32_t *results, size_t count);

int32_t rhs2116_ac_nanovolts(uint16_t raw, bool twos_complement);
int32_t rhs2116_dc_microvolts(uint16_t raw);

#ifdef __cplusplus
}
#endif

#endif
