#pragma once

#include "driver_rhs2116_nrfx.h"
#include <zephyr/kernel.h>

#define EMG_CHANNELS                 RHS2116_CHANNEL_COUNT
#define EMG_SAMPLES_PER_NOTIFICATION 7U
#define EMG_DEFAULT_SAMPLE_RATE_HZ   500U
#define EMG_MIN_SAMPLE_RATE_HZ       100
#define EMG_MAX_SAMPLE_RATE_HZ       2000
#define EMG_PACKET_HEADER            0x04U
#define EMG_ADC_OFFSET               (4U + (EMG_SAMPLES_PER_NOTIFICATION - 1U) * 2U)
#define EMG_PACKET_SIZE              (EMG_ADC_OFFSET + EMG_SAMPLES_PER_NOTIFICATION * EMG_CHANNELS * 2U)
#define EMG_RATE_MASK                BIT_MASK(16)
#define EMG_LOWER_MASK               GENMASK(9, 0)
#define EMG_UPPER_MASK               GENMASK(24, 10)
#define EMG_DSP_ENABLE               BIT(25)
#define EMG_DSP_CUTOFF_MASK          GENMASK(29, 26)
// #define EMG_DEFAULT_FILTER           (EMG_DSP_ENABLE | FIELD_PREP(EMG_DSP_CUTOFF_MASK, 10))
#define EMG_DEFAULT_FILTER (FIELD_PREP(EMG_LOWER_MASK, 10U + 1U) | \
                            FIELD_PREP(EMG_UPPER_MASK, 500U + 1U) | \
                            EMG_DSP_ENABLE | \
                            FIELD_PREP(EMG_DSP_CUTOFF_MASK, 10U))

BUILD_ASSERT(EMG_PACKET_SIZE == 240U, "FAD3 V4 notification must be 240 bytes");

extern rhs2116_handle_t rhs;

int init_rhs2116(void);
void log_rhs2116_rom(void);
int rhs2116_set_filter(uint32_t filter);
