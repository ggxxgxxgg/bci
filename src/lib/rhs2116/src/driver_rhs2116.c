/* SPDX-License-Identifier: Apache-2.0 */
#include "driver_rhs2116.h"

#include <errno.h>

#define REGISTER_FLAGS (RHS2116_FLAG_UPDATE | RHS2116_FLAG_CLEAR_MONITOR)
#define CONVERT_FLAGS (REGISTER_FLAGS | RHS2116_FLAG_DC | RHS2116_FLAG_RESET_DSP)
#define READ_ID UINT32_C(0xc0ff0000)

uint32_t rhs2116_cmd_read(uint8_t reg, uint32_t flags)
{
	return UINT32_C(0xc0000000) | (flags & REGISTER_FLAGS) | ((uint32_t)reg << 16);
}

uint32_t rhs2116_cmd_write(uint8_t reg, uint32_t flags, uint16_t value)
{
	return UINT32_C(0x80000000) | (flags & REGISTER_FLAGS) | ((uint32_t)reg << 16) | value;
}

uint32_t rhs2116_cmd_convert(uint8_t channel, uint32_t flags)
{
	return (flags & CONVERT_FLAGS) | ((uint32_t)(channel & 0x3f) << 16);
}

int rhs2116_exchange(const rhs2116_handle_t *handle, uint32_t command, uint32_t *result)
{
	uint8_t tx[4] = {command >> 24, command >> 16, command >> 8, command};
	uint8_t rx[4];

	if (handle == NULL || handle->transfer == NULL || result == NULL) {
		return -EINVAL;
	}

	int err = handle->transfer(handle->context, tx, rx);

	if (err == 0) {
		*result = ((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16) |
			  ((uint32_t)rx[2] << 8) | rx[3];
	}

	return err;
}

int rhs2116_execute(const rhs2116_handle_t *handle, const uint32_t *commands,
		    uint32_t *results, size_t count)
{
	uint32_t reply;

	if (commands == NULL || results == NULL || count == 0 || count > SIZE_MAX - 2) {
		return -EINVAL;
	}

	for (size_t frame = 0; frame < count + 2; ++frame) {
		uint32_t command = frame < count ? commands[frame] : READ_ID;
		int err = rhs2116_exchange(handle, command, &reply);

		if (err != 0) {
			return err;
		}
		if (frame >= 2) {
			results[frame - 2] = reply;
		}
	}

	return 0;
}

int rhs2116_read_register(const rhs2116_handle_t *handle, uint8_t reg,
			  uint32_t flags, uint16_t *value)
{
	uint32_t command = rhs2116_cmd_read(reg, flags);
	uint32_t result;

	if (value == NULL || (flags & ~REGISTER_FLAGS) != 0) {
		return -EINVAL;
	}

	int err = rhs2116_execute(handle, &command, &result, 1);

	if (err != 0) {
		return err;
	}
	if (result > UINT16_MAX) {
		return -EIO;
	}

	*value = result;
	return 0;
}

int rhs2116_write_register(const rhs2116_handle_t *handle, uint8_t reg,
			   uint32_t flags, uint16_t value)
{
	uint32_t command = rhs2116_cmd_write(reg, flags, value);
	uint32_t result;

	if ((flags & ~REGISTER_FLAGS) != 0 ||
	    !((reg <= RHS2116_REG_AC_POWER) || reg == RHS2116_REG_FAST_SETTLE ||
	      reg == RHS2116_REG_LOWER_BW_SELECT ||
	      (reg >= RHS2116_REG_STIM_ENABLE_A && reg <= RHS2116_REG_DC_POWER) ||
	      reg == RHS2116_REG_STIM_ON || reg == RHS2116_REG_STIM_POLARITY ||
	      reg == RHS2116_REG_RECOVERY_SWITCH || reg == RHS2116_REG_RECOVERY_ENABLE ||
	      (reg >= RHS2116_REG_NEGATIVE_CURRENT_BASE &&
	       reg < RHS2116_REG_NEGATIVE_CURRENT_BASE + RHS2116_CHANNEL_COUNT) ||
	      (reg >= RHS2116_REG_POSITIVE_CURRENT_BASE &&
	       reg < RHS2116_REG_POSITIVE_CURRENT_BASE + RHS2116_CHANNEL_COUNT))) {
		return -EINVAL;
	}

	int err = rhs2116_execute(handle, &command, &result, 1);

	if (err != 0) {
		return err;
	}

	return result == (UINT32_C(0xffff0000) | value) ? 0 : -EIO;
}

int rhs2116_clear_adc(const rhs2116_handle_t *handle)
{
	const uint32_t command = RHS2116_CMD_CLEAR;
	uint32_t result;
	int err = rhs2116_execute(handle, &command, &result, 1);

	if (err != 0) {
		return err;
	}

	return (result & UINT32_C(0x7fffffff)) == 0 ? 0 : -EIO;
}

int rhs2116_info(const rhs2116_handle_t *handle, rhs2116_info_t *info)
{
	const uint32_t commands[] = {
		rhs2116_cmd_read(RHS2116_REG_VENDOR_1, 0),
		rhs2116_cmd_read(RHS2116_REG_VENDOR_2, 0),
		rhs2116_cmd_read(RHS2116_REG_VENDOR_3, 0),
		rhs2116_cmd_read(RHS2116_REG_REVISION_CHANNELS, 0),
		READ_ID,
	};
	uint32_t results[sizeof(commands) / sizeof(commands[0])];

	if (info == NULL) {
		return -EINVAL;
	}

	int err = rhs2116_execute(handle, commands, results, sizeof(results) / sizeof(results[0]));

	if (err != 0) {
		return err;
	}

	if (results[0] != 0x494e || results[1] != 0x5441 || results[2] != 0x4e00 ||
	    results[3] > UINT16_MAX || (uint8_t)results[3] != RHS2116_CHANNEL_COUNT ||
	    results[4] != RHS2116_CHIP_ID) {
		return -ENODEV;
	}

	*info = (rhs2116_info_t){
		.chip_id = results[4],
		.die_revision = results[3] >> 8,
		.channels = (uint8_t)results[3],
	};
	return 0;
}

int rhs2116_init(const rhs2116_handle_t *handle)
{
	/* Recording defaults use ADC bias for up to 120 kS/s and disable the
	 * rate-dependent DSP high-pass filter. The two stimulation enables are
	 * cleared before writing the triggered configuration registers.
	 */
	static const struct {
		uint8_t reg;
		uint16_t value;
	} recording_config[] = {
		{RHS2116_REG_ADC_BIAS, 0x0828},
		{RHS2116_REG_ADC_FORMAT, 0x0500},
		{RHS2116_REG_IMPEDANCE_CONTROL, 0x0040},
		{RHS2116_REG_IMPEDANCE_DAC, 0x0080},
		{RHS2116_REG_UPPER_BW_1, 0x0016},
		{RHS2116_REG_UPPER_BW_2, 0x0017},
		{RHS2116_REG_LOWER_BW_A, 0x00a8},
		{RHS2116_REG_LOWER_BW_B, 0x000a},
		{RHS2116_REG_AC_POWER, 0xffff},
		{RHS2116_REG_FAST_SETTLE, 0},
		{RHS2116_REG_LOWER_BW_SELECT, 0xffff},
		{RHS2116_REG_STIM_STEP, 0x00e2},
		{RHS2116_REG_STIM_BIAS, 0x00aa},
		{RHS2116_REG_RECOVERY_TARGET, 0x0080},
		{RHS2116_REG_RECOVERY_LIMIT, 0x4f00},
		{RHS2116_REG_STIM_ON, 0},
		{RHS2116_REG_STIM_POLARITY, 0},
		{RHS2116_REG_RECOVERY_SWITCH, 0},
		{RHS2116_REG_RECOVERY_ENABLE, 0},
	};
	rhs2116_info_t info;
	uint32_t ignored;
	uint16_t compliance;
	int err = rhs2116_exchange(handle, READ_ID, &ignored);

	if (err != 0) {
		return err;
	}
	err = rhs2116_info(handle, &info);
	if (err != 0) {
		return err;
	}
	err = rhs2116_write_register(handle, RHS2116_REG_STIM_ENABLE_A, 0, 0);
	if (err != 0) {
		return err;
	}
	err = rhs2116_write_register(handle, RHS2116_REG_STIM_ENABLE_B, 0, 0);
	if (err != 0) {
		return err;
	}
	/* Power all DC amplifiers to avoid the excess supply current erratum. */
	err = rhs2116_write_register(handle, RHS2116_REG_DC_POWER, 0, 0xffff);
	if (err != 0) {
		return err;
	}
	err = rhs2116_clear_adc(handle);
	if (err != 0) {
		return err;
	}

	for (size_t i = 0; i < sizeof(recording_config) / sizeof(recording_config[0]); ++i) {
		err = rhs2116_write_register(handle, recording_config[i].reg, 0,
					     recording_config[i].value);
		if (err != 0) {
			return err;
		}
	}

	for (uint8_t channel = 0; channel < RHS2116_CHANNEL_COUNT; ++channel) {
		err = rhs2116_write_register(handle, RHS2116_REG_NEGATIVE_CURRENT_BASE + channel,
					     0, 0x8000);
		if (err != 0) {
			return err;
		}
		err = rhs2116_write_register(handle, RHS2116_REG_POSITIVE_CURRENT_BASE + channel,
					     0, 0x8000);
		if (err != 0) {
			return err;
		}
	}

	return rhs2116_read_register(handle, RHS2116_REG_COMPLIANCE,
				     RHS2116_FLAG_UPDATE | RHS2116_FLAG_CLEAR_MONITOR,
				     &compliance);
}

rhs2116_sample_t rhs2116_decode_sample(uint32_t result, bool include_dc)
{
	return (rhs2116_sample_t){
		.ac = result >> 16,
		.dc = include_dc ? result & 0x3ff : 0,
	};
}

int rhs2116_convert(const rhs2116_handle_t *handle, uint8_t channel,
		    uint32_t flags, rhs2116_sample_t *sample)
{
	uint32_t command = rhs2116_cmd_convert(channel, flags);
	uint32_t result;

	if (sample == NULL || (channel >= RHS2116_CHANNEL_COUNT && channel != RHS2116_CONVERT_NEXT) ||
	    (flags & ~CONVERT_FLAGS) != 0) {
		return -EINVAL;
	}

	int err = rhs2116_execute(handle, &command, &result, 1);

	if (err == 0) {
		*sample = rhs2116_decode_sample(result, (flags & RHS2116_FLAG_DC) != 0);
	}

	return err;
}

int rhs2116_read_channels(const rhs2116_handle_t *handle, bool include_dc,
			  rhs2116_sample_t samples[RHS2116_CHANNEL_COUNT])
{
	return rhs2116_read_channels_flags(handle, include_dc ? RHS2116_FLAG_DC : 0, samples);
}

int rhs2116_read_channels_flags(const rhs2116_handle_t *handle, uint32_t flags,
				rhs2116_sample_t samples[RHS2116_CHANNEL_COUNT])
{
	uint32_t commands[RHS2116_CHANNEL_COUNT];
	uint32_t results[RHS2116_CHANNEL_COUNT];

	if (samples == NULL || (flags & ~CONVERT_FLAGS) != 0) {
		return -EINVAL;
	}

	for (uint8_t channel = 0; channel < RHS2116_CHANNEL_COUNT; ++channel) {
		commands[channel] = rhs2116_cmd_convert(channel, flags);
	}

	int err = rhs2116_execute(handle, commands, results, RHS2116_CHANNEL_COUNT);

	if (err != 0) {
		return err;
	}

	for (size_t channel = 0; channel < RHS2116_CHANNEL_COUNT; ++channel) {
		samples[channel] = rhs2116_decode_sample(results[channel], (flags & RHS2116_FLAG_DC) != 0);
	}

	return 0;
}

struct rhs2116_bandwidth {
	uint16_t hz;
	uint16_t first;
	uint16_t second;
};

/* RHS2116 bandwidth register codes in descending cutoff order. */
static const struct rhs2116_bandwidth upper_bandwidths[] = {
	{20000, 0x0008, 0x0004},
	{15000, 0x000b, 0x0008},
	{10000, 0x0011, 0x0010},
	{7500, 0x0016, 0x0017},
	{5000, 0x0021, 0x0025},
	{3000, 0x0043, 0x004d},
	{2500, 0x004d, 0x0059},
	{2000, 0x005b, 0x006c},
	{1500, 0x0081, 0x0097},
	{1000, 0x00ae, 0x00de},
	{750, 0x00e9, 0x0124},
	{500, 0x015e, 0x01ab},
	{300, 0x0246, 0x02c2},
	{250, 0x02aa, 0x0345},
	{200, 0x0358, 0x0407},
	{150, 0x046c, 0x0548},
	{100, 0x06a6, 0x07c5},
	{0, 0x06a6, 0x07c5},
};

static const struct rhs2116_bandwidth lower_bandwidths[] = {
	{1000, 0x000a, 0x000a},
	{500, 0x000d, 0x000d},
	{300, 0x000f, 0x000f},
	{250, 0x0011, 0x0011},
	{200, 0x0012, 0x0012},
	{150, 0x0015, 0x0015},
	{100, 0x0019, 0x0019},
	{75, 0x001c, 0x001c},
	{50, 0x0022, 0x0022},
	{30, 0x002c, 0x002c},
	{25, 0x0030, 0x0030},
	{20, 0x0036, 0x0036},
	{15, 0x003e, 0x003e},
	{10, 0x0085, 0x0085},
	{5, 0x0092, 0x0092},
	{3, 0x0114, 0x0114},
	{2, 0x0188, 0x0188},
	{1, 0x032c, 0x032c},
	{0, 0x3e10, 0x3e10},
};

static const struct rhs2116_bandwidth *select_bandwidth(const struct rhs2116_bandwidth *table,
						       uint16_t hz)
{
	while (hz < table->hz) {
		++table;
	}
	return table;
}

int rhs2116_configure_filter(const rhs2116_handle_t *handle, int lower_hz, int upper_hz,
			    bool dsp, uint8_t dsp_cutoff)
{
	static const struct rhs2116_bandwidth default_upper = {7500, 0x0016, 0x0017};
	static const struct rhs2116_bandwidth default_lower = {5, 0x00a8, 0x000a};
	const struct rhs2116_bandwidth *upper = &default_upper;
	const struct rhs2116_bandwidth *lower = &default_lower;

	if (lower_hz < -1 || lower_hz > 1000 || upper_hz < -1 || upper_hz > 20000 ||
	    dsp_cutoff > 15) {
		return -EINVAL;
	}
	if (upper_hz >= 0) {
		upper = upper_hz == 0 ? upper_bandwidths : select_bandwidth(upper_bandwidths, upper_hz);
	}
	if (lower_hz >= 0) {
		lower = select_bandwidth(lower_bandwidths, lower_hz);
	}

	const struct {
		uint8_t reg;
		uint16_t value;
	} settings[] = {
		{RHS2116_REG_UPPER_BW_1, upper->first},
		{RHS2116_REG_UPPER_BW_2, upper->second},
		{RHS2116_REG_LOWER_BW_A, lower->first},
		{RHS2116_REG_LOWER_BW_B, lower->second},
		{RHS2116_REG_ADC_FORMAT, 0x0500 | (dsp ? 0x0010 : 0) | dsp_cutoff},
	};

	for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
		int err = rhs2116_write_register(handle, settings[i].reg, 0, settings[i].value);

		if (err != 0) {
			return err;
		}
	}
	return 0;
}

int32_t rhs2116_ac_nanovolts(uint16_t raw, bool twos_complement)
{
	int32_t code = raw;

	if (!twos_complement) {
		code -= 32768;
	} else if ((raw & 0x8000) != 0) {
		code -= 65536;
	}

	return 195 * code;
}

int32_t rhs2116_dc_microvolts(uint16_t raw)
{
	/* Discard the unreliable least significant bit per the datasheet. */
	return -19230 * ((int32_t)(raw & 0x3fe) - 512);
}
