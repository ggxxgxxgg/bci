/*
 * nRF52833 FADE/FAD1/FAD2/FAD3 EMG peripheral.
 *
 * FAD1 receives JSON commands, FAD2 notifies JSON replies, and FAD3
 * notifies 421-byte packets of RHS2116 AC samples.
 *
 * Packet layout (big endian):
 *   0x02 | { uint64 tick_us, uint16 channel_count=16, uint16 ch[16] } x 10
 *
 */
#include "driver_rhs2116_nrfx.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/att.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/data/json.h>
#include <zephyr/logging/log.h>
#if defined(CONFIG_MCUMGR_TRANSPORT_BT)
#include <zephyr/mgmt/mcumgr/transport/smp_bt.h>
#endif
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>

LOG_MODULE_REGISTER(fade_emg, LOG_LEVEL_INF);

#define DEVICE_NAME     CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1U)

#define EMG_CHANNELS                 RHS2116_CHANNEL_COUNT
#define EMG_SAMPLES_PER_NOTIFICATION 10U
#define EMG_DEFAULT_SAMPLE_RATE_HZ   500U
#define EMG_MIN_SAMPLE_RATE_HZ       100
#define EMG_MAX_SAMPLE_RATE_HZ       2000
#define EMG_PACKET_HEADER            0x02U
#define EMG_RECORD_SIZE              (8U + 2U + EMG_CHANNELS * 2U)
#define EMG_PACKET_SIZE                                                                    \
	(1U + EMG_SAMPLES_PER_NOTIFICATION * EMG_RECORD_SIZE)
#define LT3471_STARTUP_DELAY_MS 100
#define EMG_RATE_MASK BIT_MASK(16)
#define EMG_LOWER_MASK GENMASK(9, 0)
#define EMG_UPPER_MASK GENMASK(24, 10)
#define EMG_DSP_ENABLE BIT(25)
#define EMG_DSP_CUTOFF_MASK GENMASK(29, 26)
#define EMG_DEFAULT_FILTER (EMG_DSP_ENABLE | FIELD_PREP(EMG_DSP_CUTOFF_MASK, 10))

BUILD_ASSERT(EMG_PACKET_SIZE == 421U, "FAD3 notification must be 421 bytes");

static struct bt_uuid_16 service_uuid = BT_UUID_INIT_16(0xFADE);
static struct bt_uuid_16 cmd_uuid = BT_UUID_INIT_16(0xFAD1);
static struct bt_uuid_16 resp_uuid = BT_UUID_INIT_16(0xFAD2);
static struct bt_uuid_16 data_uuid = BT_UUID_INIT_16(0xFAD3);

static atomic_t emg_subscribed;
static atomic_t ble_connected;
/* Odd generations are active. Each start/stop invalidates old packets. */
static atomic_t stream_generation;
static atomic_t emg_config = ATOMIC_INIT(EMG_DEFAULT_SAMPLE_RATE_HZ | RHS2116_FLAG_UPDATE |
				       RHS2116_FLAG_CLEAR_MONITOR | RHS2116_FLAG_DC);
static atomic_t emg_filter = ATOMIC_INIT(EMG_DEFAULT_FILTER);
static bool rhs_ready;

static const struct gpio_dt_spec lt3471_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), lt3471_en_gpios);
static const struct gpio_dt_spec rhs2116_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rhs2116_en_gpios);
static const struct gpio_dt_spec rhs2116_stim_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rhs2116_stim_en_gpios);
static rhs2116_handle_t rhs;

struct emg_packet {
	atomic_val_t generation;
	uint8_t bytes[EMG_PACKET_SIZE];
};

K_MSGQ_DEFINE(emg_packets, sizeof(struct emg_packet), 12, 4);
static atomic_t fad3_submitted;
static atomic_t fad3_completed;
static atomic_t fad3_failed;
static void send_emg_packet(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(emg_send_work, send_emg_packet);

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xde, 0xfa),
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static const struct bt_data sd[] = {
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xde, 0xfa),
#if defined(CONFIG_MCUMGR_TRANSPORT_BT)
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, SMP_BT_SVC_UUID_VAL),
#endif
};

static ssize_t cmd_write_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    const void *buf, uint16_t len, uint16_t offset, uint8_t flags);
static void emg_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value);

BT_GATT_SERVICE_DEFINE(emg_svc,
	BT_GATT_PRIMARY_SERVICE(&service_uuid.uuid),
	BT_GATT_CHARACTERISTIC(&cmd_uuid.uuid,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
			       BT_GATT_PERM_WRITE, NULL, cmd_write_cb, NULL),
	BT_GATT_CHARACTERISTIC(&resp_uuid.uuid, BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_NONE, NULL, NULL, NULL),
	BT_GATT_CCC(NULL, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(&data_uuid.uuid, BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_NONE, NULL, NULL, NULL),
	BT_GATT_CCC(emg_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

/*
 * Attribute layout:
 *   0 primary service
 *   1 FAD1 declaration, 2 FAD1 value
 *   3 FAD2 declaration, 4 FAD2 value, 5 FAD2 CCC
 *   6 FAD3 declaration, 7 FAD3 value, 8 FAD3 CCC
 */
BUILD_ASSERT(ARRAY_SIZE(attr_emg_svc) == 9U, "unexpected FADE attribute layout");
#define RESP_ATTR (&emg_svc.attrs[4])
#define DATA_ATTR (&emg_svc.attrs[7])

struct fade_command {
	int32_t cmd;
	int32_t req;
	int32_t sr;
	bool u;
	bool m;
	bool d;
	bool h;
	int32_t lb;
	int32_t ub;
	bool dsp;
	int32_t dspCf;
};

enum fade_command_field {
	FADE_FIELD_CMD,
	FADE_FIELD_REQ,
	FADE_FIELD_RATE,
	FADE_FIELD_UPDATE,
	FADE_FIELD_CLEAR_MONITOR,
	FADE_FIELD_DC,
	FADE_FIELD_RESET_DSP,
	FADE_FIELD_LOWER,
	FADE_FIELD_UPPER,
	FADE_FIELD_DSP,
	FADE_FIELD_DSP_CUTOFF,
};

static const struct json_obj_descr fade_command_descr[] = {
	[FADE_FIELD_CMD] = JSON_OBJ_DESCR_PRIM(struct fade_command, cmd, JSON_TOK_NUMBER),
	[FADE_FIELD_REQ] = JSON_OBJ_DESCR_PRIM(struct fade_command, req, JSON_TOK_NUMBER),
	[FADE_FIELD_RATE] = JSON_OBJ_DESCR_PRIM(struct fade_command, sr, JSON_TOK_NUMBER),
	[FADE_FIELD_UPDATE] = JSON_OBJ_DESCR_PRIM(struct fade_command, u, JSON_TOK_TRUE),
	[FADE_FIELD_CLEAR_MONITOR] = JSON_OBJ_DESCR_PRIM(struct fade_command, m, JSON_TOK_TRUE),
	[FADE_FIELD_DC] = JSON_OBJ_DESCR_PRIM(struct fade_command, d, JSON_TOK_TRUE),
	[FADE_FIELD_RESET_DSP] = JSON_OBJ_DESCR_PRIM(struct fade_command, h, JSON_TOK_TRUE),
	[FADE_FIELD_LOWER] = JSON_OBJ_DESCR_PRIM(struct fade_command, lb, JSON_TOK_NUMBER),
	[FADE_FIELD_UPPER] = JSON_OBJ_DESCR_PRIM(struct fade_command, ub, JSON_TOK_NUMBER),
	[FADE_FIELD_DSP] = JSON_OBJ_DESCR_PRIM(struct fade_command, dsp, JSON_TOK_TRUE),
	[FADE_FIELD_DSP_CUTOFF] = JSON_OBJ_DESCR_PRIM(struct fade_command, dspCf, JSON_TOK_NUMBER),
};

static uint32_t update_flag(uint32_t config, uint32_t flag, bool enabled)
{
	return enabled ? config | flag : config & ~flag;
}

static const char *flag_as_json(uint32_t config, uint32_t flag)
{
	return (config & flag) ? "true" : "false";
}

static int apply_emg_filter(uint32_t filter)
{
	/* Zero-encoded bandwidth fields retain the reference startup settings.
	 * Explicit zero selects the endpoint of the reference lookup table.
	 */
	return rhs2116_configure_filter(&rhs, (int)FIELD_GET(EMG_LOWER_MASK, filter) - 1,
				       (int)FIELD_GET(EMG_UPPER_MASK, filter) - 1,
				       (filter & EMG_DSP_ENABLE) != 0,
				       FIELD_GET(EMG_DSP_CUTOFF_MASK, filter));
}

static void send_response(struct bt_conn *conn, int cmd, int req, bool success, const char *extra)
{
	char response[256];
	int len;

	if (!bt_gatt_is_subscribed(conn, RESP_ATTR, BT_GATT_CCC_NOTIFY)) {
		return;
	}
	len = snprintf(response, sizeof(response),
		       "{\"cmd\":%d,\"req\":%d,\"status\":\"%s\",\"ok\":%d%s}",
		       cmd, req, success ? "success" : "fail", success, extra);
	if (len <= 0 || len >= (int)sizeof(response)) {
		return;
	}
	(void)bt_gatt_notify(conn, RESP_ATTR, response, (uint16_t)len);
}

static void set_streaming(bool enabled)
{
	atomic_val_t generation = atomic_get(&stream_generation);

	while ((bool)(generation & 1) != enabled) {
		if (atomic_cas(&stream_generation, generation, generation + 1)) {
			return;
		}
		generation = atomic_get(&stream_generation);
	}
}

static void log_ble_link(struct bt_conn *conn)
{
	struct bt_conn_info info;

	if (bt_conn_get_info(conn, &info) != 0 ||
	    info.le.phy == NULL || info.le.data_len == NULL) {
		return;
	}

	LOG_INF("BLE link: interval=%u us latency=%u TX PHY=%u RX PHY=%u LL TX=%u RX=%u MTU=%u",
		info.le.interval_us, info.le.latency, info.le.phy->tx_phy, info.le.phy->rx_phy,
		info.le.data_len->tx_max_len, info.le.data_len->rx_max_len, bt_gatt_get_mtu(conn));
}

static ssize_t cmd_write_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	char cmd_buffer[160];
	struct fade_command request = {0};

	ARG_UNUSED(attr);
	ARG_UNUSED(flags);

	if (offset != 0U) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
	}
	if (len == 0U || len >= sizeof(cmd_buffer)) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}
	memcpy(cmd_buffer, buf, len);
	cmd_buffer[len] = '\0';

	int64_t fields = json_obj_parse(cmd_buffer, len, fade_command_descr,
					ARRAY_SIZE(fade_command_descr), &request);
	if (fields < 0 || !(fields & BIT(FADE_FIELD_CMD))) {
		send_response(conn, -1, 0, false, ",\"data\":\"\",\"error\":\"invalid JSON command\"");
		return (ssize_t)len;
	}

	switch (request.cmd) {
	case 8: {
		char extra[40];
		uint32_t config = atomic_get(&emg_config);
		uint32_t filter = atomic_get(&emg_filter);

		if (fields & BIT(FADE_FIELD_RATE)) {
			if (request.sr < EMG_MIN_SAMPLE_RATE_HZ ||
			    request.sr > EMG_MAX_SAMPLE_RATE_HZ) {
				send_response(conn, 8, request.req, false,
					      ",\"data\":\"\",\"error\":\"sr must be 100-2000 Hz\"");
				break;
			}
			config = (config & ~EMG_RATE_MASK) | (uint32_t)request.sr;
		}
		if (fields & BIT(FADE_FIELD_UPDATE)) {
			config = update_flag(config, RHS2116_FLAG_UPDATE, request.u);
		}
		if (fields & BIT(FADE_FIELD_CLEAR_MONITOR)) {
			config = update_flag(config, RHS2116_FLAG_CLEAR_MONITOR, request.m);
		}
		if (fields & BIT(FADE_FIELD_DC)) {
			config = update_flag(config, RHS2116_FLAG_DC, request.d);
		}
		if (fields & BIT(FADE_FIELD_RESET_DSP)) {
			config = update_flag(config, RHS2116_FLAG_RESET_DSP, request.h);
		}
		if (request.lb < 0 || request.lb > 1000 || request.ub < 0 || request.ub > 20000 ||
		    request.dspCf < 0 || request.dspCf > 15) {
			send_response(conn, 8, request.req, false,
				      ",\"data\":\"\",\"error\":\"filter out of range\"");
			break;
		}
		if (fields & BIT(FADE_FIELD_LOWER)) {
			filter = (filter & ~EMG_LOWER_MASK) | FIELD_PREP(EMG_LOWER_MASK, request.lb + 1);
		}
		if (fields & BIT(FADE_FIELD_UPPER)) {
			filter = (filter & ~EMG_UPPER_MASK) | FIELD_PREP(EMG_UPPER_MASK, request.ub + 1);
		}
		if (fields & BIT(FADE_FIELD_DSP)) {
			filter = update_flag(filter, EMG_DSP_ENABLE, request.dsp);
		}
		if (fields & BIT(FADE_FIELD_DSP_CUTOFF)) {
			filter = (filter & ~EMG_DSP_CUTOFF_MASK) |
				 FIELD_PREP(EMG_DSP_CUTOFF_MASK, request.dspCf);
		}

		bool config_changed = atomic_set(&emg_config, config) != (atomic_val_t)config;
		bool filter_changed = atomic_set(&emg_filter, filter) != (atomic_val_t)filter;

		if (config_changed || filter_changed) {
			/* Invalidate packets built with the old configuration. */
			atomic_add(&stream_generation, 2);
		}
		snprintf(extra, sizeof(extra), ",\"data\":\"\",\"sr\":%u",
			 (unsigned int)(config & EMG_RATE_MASK));
		send_response(conn, 8, request.req, true, extra);
		break;
	}
	case 3:
		if (!rhs_ready) {
			send_response(conn, 3, request.req, false,
				      ",\"data\":\"\",\"error\":\"RHS2116 unavailable\"");
		} else if (bt_gatt_get_mtu(conn) < EMG_PACKET_SIZE + 3U) {
			send_response(conn, 3, request.req, false,
				      ",\"data\":\"\",\"error\":\"MTU too small\"");
		} else {
			log_ble_link(conn);
			set_streaming(true);
			send_response(conn, 3, request.req, true, ",\"data\":\"\"");
		}
		break;
	case 5:
		set_streaming(false);
		send_response(conn, 5, request.req, true, ",\"data\":\"\"");
		break;
	case 4:
		/* Keep req=4 for the existing host heartbeat. */
		send_response(conn, 4, 4, true, ",\"data\":\"\"");
		break;
	case 7: {
		char extra[192];
		uint32_t config = atomic_get(&emg_config);
		uint32_t filter = atomic_get(&emg_filter);
		unsigned int rate = config & EMG_RATE_MASK;
		unsigned int lower = FIELD_GET(EMG_LOWER_MASK, filter);
		unsigned int upper = FIELD_GET(EMG_UPPER_MASK, filter);

		snprintf(extra, sizeof(extra),
			 ",\"sr\":%u,\"ch\":%u,\"n\":%u,"
			 "\"data\":\"{\\\"sr\\\":%u,\\\"u\\\":%s,\\\"m\\\":%s,\\\"d\\\":%s,"
			 "\\\"h\\\":%s,\\\"lb\\\":%u,\\\"ub\\\":%u,\\\"dsp\\\":%s,\\\"dspCf\\\":%u}\"",
			 rate, (unsigned int)EMG_CHANNELS, EMG_SAMPLES_PER_NOTIFICATION, rate,
			 flag_as_json(config, RHS2116_FLAG_UPDATE),
			 flag_as_json(config, RHS2116_FLAG_CLEAR_MONITOR),
			 flag_as_json(config, RHS2116_FLAG_DC),
			 flag_as_json(config, RHS2116_FLAG_RESET_DSP), lower == 0 ? 0 : lower - 1,
			 upper == 0 ? 0 : upper - 1, flag_as_json(filter, EMG_DSP_ENABLE),
			 (unsigned int)FIELD_GET(EMG_DSP_CUTOFF_MASK, filter));
		send_response(conn, 7, request.req, true, extra);
		break;
	}
	default:
		send_response(conn, request.cmd, request.req, false,
			      ",\"data\":\"\",\"error\":\"unknown cmd\"");
		break;
	}

	return (ssize_t)len;
}

static void emg_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	atomic_set(&emg_subscribed, (value & BT_GATT_CCC_NOTIFY) != 0U);
	LOG_INF("FAD3 notifications %s", atomic_get(&emg_subscribed) ? "enabled" : "disabled");
}

static void log_rhs2116_rom(void)
{
	uint32_t commands[5];
	uint32_t replies[ARRAY_SIZE(commands)];

	for (size_t i = 0; i < ARRAY_SIZE(commands); ++i) {
		commands[i] = rhs2116_cmd_read(RHS2116_REG_VENDOR_1 + i, 0);
	}

	int err = rhs2116_execute(&rhs, commands, replies, ARRAY_SIZE(commands));

	if (err != 0) {
		LOG_ERR("RHS2116 SPI ROM read failed (%d)", err);
		return;
	}

	LOG_ERR("RHS2116 ROM 251-255: %08x %08x %08x %08x %08x",
		replies[0], replies[1], replies[2], replies[3], replies[4]);
}

static int initialize_rhs2116(void)
{
	int err;

	if (!gpio_is_ready_dt(&lt3471_en) || !gpio_is_ready_dt(&rhs2116_en) ||
	    !gpio_is_ready_dt(&rhs2116_stim_en)) {
		LOG_ERR("RHS2116 power or stimulation GPIO is not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&rhs2116_stim_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("RHS2116 STIM_EN GPIO configuration failed (%d)", err);
		return err;
	}
	err = gpio_pin_configure_dt(&lt3471_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("LT3471 EN GPIO configuration failed (%d)", err);
		return err;
	}
	err = gpio_pin_configure_dt(&rhs2116_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		LOG_ERR("RHS2116 VDD enable GPIO configuration failed (%d)", err);
		return err;
	}
	err = rhs2116_nrfx_bind(&rhs);
	if (err != 0) {
		LOG_ERR("RHS2116 SPI bind failed (%d)", err);
		return err;
	}

	err = gpio_pin_set_dt(&lt3471_en, 1);
	if (err != 0) {
		LOG_ERR("LT3471 enable failed (%d)", err);
		return err;
	}
	k_sleep(K_MSEC(LT3471_STARTUP_DELAY_MS));

	err = gpio_pin_set_dt(&rhs2116_en, 1);
	if (err != 0) {
		LOG_ERR("RHS2116 VDD enable failed (%d)", err);
		return err;
	}
	LOG_INF("RHS2116 VDD enable asserted");
	k_sleep(K_MSEC(10));

	err = rhs2116_init(&rhs);
	if (err != 0) {
		log_rhs2116_rom();
		return err;
	}
	err = rhs2116_write_register(&rhs, RHS2116_REG_ADC_BIAS, 0, 0x00c7);
	if (err == 0) {
		err = apply_emg_filter(EMG_DEFAULT_FILTER);
	}
	if (err != 0) {
		LOG_ERR("RHS2116 startup filter configuration failed (%d)", err);
		return err;
	}

	LOG_INF("LT3471 enabled, RHS2116 ready");
	return 0;
}

static bool stream_is_active(atomic_val_t generation)
{
	return (generation & 1) != 0 && atomic_get(&emg_subscribed) != 0;
}

static void encode_sample(uint8_t *record, uint64_t tick,
			  const rhs2116_sample_t samples[EMG_CHANNELS])
{
	sys_put_be64(tick, record);
	sys_put_be16(EMG_CHANNELS, record + 8);
	for (size_t ch = 0; ch < EMG_CHANNELS; ++ch) {
		sys_put_be16(samples[ch].ac, record + 10 + 2 * ch);
	}
}

K_TIMER_DEFINE(emg_sample_timer, NULL, NULL);

static void start_sample_timer(uint32_t rate)
{
	k_timeout_t period = K_TICKS(DIV_ROUND_CLOSEST(CONFIG_SYS_CLOCK_TICKS_PER_SEC, rate));

	k_timer_start(&emg_sample_timer, period, period);
}

static void sampler_thread_fn(void *p1, void *p2, void *p3)
{
	struct emg_packet packet = {.bytes = {EMG_PACKET_HEADER}};
	rhs2116_sample_t samples[EMG_CHANNELS];
	uint64_t epoch_us = k_ticks_to_us_floor64(k_uptime_ticks());
	uint64_t sample_index = 0;
	uint64_t stats_start = epoch_us;
	uint32_t config = atomic_get(&emg_config);
	uint32_t applied_filter = EMG_DEFAULT_FILTER;
	uint32_t rate = config & EMG_RATE_MASK;
	size_t count = 0;
	uint32_t scans = 0;
	uint32_t missed_periods = 0;
	uint32_t spi_errors = 0;
	uint32_t queue_drops = 0;
	uint32_t longest_scan_us = 0;
	atomic_val_t last_submitted = atomic_get(&fad3_submitted);
	atomic_val_t last_completed = atomic_get(&fad3_completed);
	atomic_val_t last_failed = atomic_get(&fad3_failed);
	bool missed = false;
	bool spi_error = false;
	bool queue_full = false;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	start_sample_timer(rate);
	for (;;) {
		/* The timer wakes this thread. SPI and packet assembly run in thread context. */
		uint32_t expirations = k_timer_status_sync(&emg_sample_timer);
		uint64_t tick = k_ticks_to_us_floor64(k_uptime_ticks());
		atomic_val_t generation = atomic_get(&stream_generation);
		uint32_t requested_config = atomic_get(&emg_config);
		uint32_t requested_filter = atomic_get(&emg_filter);
		uint32_t requested_rate = requested_config & EMG_RATE_MASK;

		if (requested_config != config) {
			config = requested_config;
			count = 0;
		}
		bool rate_changed = requested_rate != rate;

		if (rate_changed) {
			rate = requested_rate;
			epoch_us = tick;
			sample_index = 0;
			start_sample_timer(rate);
		} else {
			sample_index += expirations;
		}
		uint32_t skipped = expirations - 1;
		if (generation != packet.generation) {
			packet.generation = generation;
			epoch_us = tick;
			sample_index = 0;
			count = 0;
			missed = false;
			spi_error = false;
			queue_full = false;
		}
		if (rate_changed || !stream_is_active(generation)) {
			count = 0;
			stats_start = tick;
			scans = 0;
			missed_periods = 0;
			spi_errors = 0;
			queue_drops = 0;
			longest_scan_us = 0;
			last_submitted = atomic_get(&fad3_submitted);
			last_completed = atomic_get(&fad3_completed);
			last_failed = atomic_get(&fad3_failed);
			continue;
		}
		if (tick - stats_start >= USEC_PER_SEC) {
			atomic_val_t submitted = atomic_get(&fad3_submitted);
			atomic_val_t completed = atomic_get(&fad3_completed);
			atomic_val_t failed = atomic_get(&fad3_failed);
			unsigned int elapsed_ms = (tick - stats_start) / USEC_PER_MSEC;

			LOG_INF("EMG %u ms: scans=%u missed=%u SPI errors=%u max scan=%u us; FAD3 queued=%u done=%u dropped=%u submit errors=%u",
				elapsed_ms, scans, missed_periods, spi_errors, longest_scan_us,
				(unsigned int)(submitted - last_submitted),
				(unsigned int)(completed - last_completed), queue_drops,
				(unsigned int)(failed - last_failed));
			stats_start = tick;
			scans = 0;
			missed_periods = 0;
			spi_errors = 0;
			queue_drops = 0;
			longest_scan_us = 0;
			last_submitted = submitted;
			last_completed = completed;
			last_failed = failed;
		}
		missed_periods += skipped;
		if (skipped != 0 && !missed) {
			LOG_WRN("RHS2116 sampling missed at least one period");
			missed = true;
		}

		uint32_t start_cycle = k_cycle_get_32();
		int err = 0;

		if (requested_filter != applied_filter) {
			count = 0;
			err = apply_emg_filter(requested_filter);
			applied_filter = err == 0 ? requested_filter : UINT32_MAX;
		}
		if (err == 0) {
			err = rhs2116_read_channels_flags(&rhs, config & ~EMG_RATE_MASK, samples);
		}
		uint32_t scan_us = k_cyc_to_us_ceil32(k_cycle_get_32() - start_cycle);

		longest_scan_us = MAX(longest_scan_us, scan_us);

		if (err != 0) {
			++spi_errors;
			if (!spi_error) {
				LOG_WRN("RHS2116 sampling failed (%d)", err);
				spi_error = true;
			}
			continue;
		}
		++scans;

		/* Encode the selected slot, including skipped slots, so wake-up
		 * jitter does not change the timestamps' sample grid.
		 */
		uint64_t sample_tick = epoch_us + DIV_ROUND_UP(sample_index * USEC_PER_SEC, rate);

		encode_sample(&packet.bytes[1 + count * EMG_RECORD_SIZE], sample_tick, samples);
		if (++count == EMG_SAMPLES_PER_NOTIFICATION) {
			count = 0;
			if (k_msgq_put(&emg_packets, &packet, K_NO_WAIT) == 0) {
				k_work_schedule(&emg_send_work, K_NO_WAIT);
			} else {
				++queue_drops;
				if (!queue_full) {
					LOG_WRN("FAD3 queue full; dropping samples");
					queue_full = true;
				}
			}
		}
	}
}

static void fad3_sent(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(user_data);

	atomic_inc(&fad3_completed);
	if (k_msgq_num_used_get(&emg_packets) != 0) {
		k_work_reschedule(&emg_send_work, K_NO_WAIT);
	}
}

static void send_emg_packet(struct k_work *work)
{
	struct emg_packet packet;
	static atomic_val_t generation;
	static bool sent;
	static bool failed;
	atomic_val_t active = atomic_get(&stream_generation);

	if (k_msgq_peek(&emg_packets, &packet) != 0) {
		return;
	}
	if (active != generation) {
		generation = active;
		sent = false;
		failed = false;
	}
	if (packet.generation == active && stream_is_active(active)) {
		/* The system workqueue uses nonblocking ATT buffer allocation. */
		struct bt_gatt_notify_params params = {
			.attr = DATA_ATTR,
			.data = packet.bytes,
			.len = sizeof(packet.bytes),
			.func = fad3_sent,
		};
		int err = bt_gatt_notify_cb(NULL, &params);

		if (err == 0) {
			atomic_inc(&fad3_submitted);
		} else {
			atomic_inc(&fad3_failed);
		}

		if (err == 0 && !sent) {
			LOG_INF("First FAD3 notification: %u bytes", EMG_PACKET_SIZE);
			sent = true;
		} else if (err != 0 && !failed) {
			LOG_WRN("FAD3 notify failed (%d)", err);
			failed = true;
		}
		if (err == -ENOMEM || err == -ENOBUFS || err == -EAGAIN) {
			k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(15));
			return;
		}
	}

	(void)k_msgq_get(&emg_packets, &packet, K_NO_WAIT);
	if (k_msgq_num_used_get(&emg_packets) != 0) {
		k_work_schedule(k_work_delayable_from_work(work), K_NO_WAIT);
	}
}

K_THREAD_STACK_DEFINE(sampler_stack, 2048);
static struct k_thread sampler_thread;

static void mtu_exchange_cb(struct bt_conn *conn, uint8_t err,
			    struct bt_gatt_exchange_params *params)
{
	ARG_UNUSED(params);
	LOG_INF("MTU exchange %s: ATT MTU=%u", err == 0U ? "ok" : "failed",
	       bt_gatt_get_mtu(conn));
}

static struct bt_gatt_exchange_params mtu_params = {
	.func = mtu_exchange_cb,
};

static void log_link_rssi(struct bt_conn *conn)
{
	uint16_t handle;
	struct net_buf *cmd;
	struct net_buf *response;
	struct bt_hci_cp_read_rssi *request;

	if (bt_hci_get_conn_handle(conn, &handle) != 0) {
		return;
	}
	cmd = bt_hci_cmd_alloc(K_NO_WAIT);
	if (cmd == NULL) {
		return;
	}
	request = net_buf_add(cmd, sizeof(*request));
	request->handle = sys_cpu_to_le16(handle);

	int err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_RSSI, cmd, &response);

	if (err == 0) {
		const struct bt_hci_rp_read_rssi *rssi = (const void *)response->data;

		LOG_INF("BLE link RSSI: %d dBm", (int)rssi->rssi);
		net_buf_unref(response);
	} else {
		LOG_WRN("BLE link RSSI read failed (%d)", err);
	}
}

static void update_link_data_length(struct bt_conn *conn, void *user_data)
{
	struct bt_conn_info info;

	ARG_UNUSED(user_data);

	if (bt_conn_get_info(conn, &info) != 0 || info.state != BT_CONN_STATE_CONNECTED) {
		return;
	}
	log_ble_link(conn);
	log_link_rssi(conn);
	if (info.le.data_len != NULL && info.le.data_len->tx_max_len >= 251) {
		return;
	}

	int err = bt_conn_le_data_len_update(conn, BT_LE_DATA_LEN_PARAM_MAX);

	if (err != 0 && err != -EALREADY) {
		LOG_WRN("Data length update failed (%d)", err);
	}
}

static void negotiate_link(struct k_work *work)
{
	ARG_UNUSED(work);

	bt_conn_foreach(BT_CONN_TYPE_LE, update_link_data_length, NULL);
}

K_WORK_DELAYABLE_DEFINE(negotiate_link_work, negotiate_link);

static void link_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *info)
{
	ARG_UNUSED(info);
	log_ble_link(conn);
}

static void link_data_len_updated(struct bt_conn *conn, struct bt_conn_le_data_len_info *info)
{
	ARG_UNUSED(info);
	log_ble_link(conn);
}

static void link_params_updated(struct bt_conn *conn, uint16_t interval,
				uint16_t latency, uint16_t timeout)
{
	ARG_UNUSED(interval);
	ARG_UNUSED(latency);
	ARG_UNUSED(timeout);
	log_ble_link(conn);
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	int ret;

	if (err != 0U) {
		LOG_ERR("connection failed (0x%02x)", err);
		return;
	}
	atomic_set(&ble_connected, 1);
	LOG_INF("connected");

	/* Let the stack start feature/PHY exchange before the DLE request. */
	k_work_reschedule(&negotiate_link_work, K_MSEC(500));

	ret = bt_gatt_exchange_mtu(conn, &mtu_params);
	if (ret != 0) {
		LOG_WRN("MTU exchange request failed (%d)", ret);
	}
}

static void advertise(struct k_work *work)
{
	struct k_work_delayable *restart = k_work_delayable_from_work(work);

	if (atomic_get(&ble_connected)) {
		return;
	}

	int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

	if (err == 0) {
		LOG_INF("BLE advertising as %s", DEVICE_NAME);
	} else if (err != -EALREADY) {
		LOG_WRN("BLE advertising start failed (%d); retrying", err);
		k_work_schedule(restart, K_SECONDS(1));
	}
}

K_WORK_DELAYABLE_DEFINE(advertise_work, advertise);

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(conn);

	set_streaming(false);
	atomic_set(&emg_subscribed, 0);
	atomic_clear(&ble_connected);
	k_work_cancel_delayable(&negotiate_link_work);
	LOG_INF("Disconnected (0x%02x)", reason);

	/* The connection slot may still be held when this callback runs. */
	k_work_schedule(&advertise_work, K_MSEC(100));
}

static void recycled(void)
{
	/* The slot is available now, so bring a pending restart forward. */
	k_work_reschedule(&advertise_work, K_NO_WAIT);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = recycled,
	.le_phy_updated = link_phy_updated,
	.le_data_len_updated = link_data_len_updated,
	.le_param_updated = link_params_updated,
};

int main(void)
{
	int err = initialize_rhs2116();

	rhs_ready = err == 0;
	if (!rhs_ready) {
		LOG_ERR("RHS2116 initialization failed (%d)", err);
	}

	err = bt_enable(NULL);
	if (err != 0) {
		LOG_ERR("Bluetooth init failed (%d)", err);
		return err;
	}

	if (rhs_ready) {
		k_thread_create(&sampler_thread, sampler_stack, K_THREAD_STACK_SIZEOF(sampler_stack),
				sampler_thread_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(5), 0,
				K_NO_WAIT);
	}

	k_work_schedule(&advertise_work, K_NO_WAIT);
	return 0;
}
