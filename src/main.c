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
#include "driver_rhs2116_zephyr.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/att.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

LOG_MODULE_REGISTER(fade_emg, LOG_LEVEL_INF);

#define DEVICE_NAME     CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1U)

#define EMG_CHANNELS                 RHS2116_CHANNEL_COUNT
#define EMG_SAMPLES_PER_NOTIFICATION 10U
#define EMG_SAMPLE_PERIOD_US         1000U
#define EMG_PACKET_HEADER            0x02U
#define EMG_RECORD_SIZE              (8U + 2U + EMG_CHANNELS * 2U)
#define EMG_PACKET_SIZE                                                                    \
	(1U + EMG_SAMPLES_PER_NOTIFICATION * EMG_RECORD_SIZE)
#define LT3471_STARTUP_DELAY_MS 100

BUILD_ASSERT(EMG_PACKET_SIZE == 421U, "FAD3 notification must be 421 bytes");

static struct bt_uuid_16 service_uuid = BT_UUID_INIT_16(0xFADE);
static struct bt_uuid_16 cmd_uuid = BT_UUID_INIT_16(0xFAD1);
static struct bt_uuid_16 resp_uuid = BT_UUID_INIT_16(0xFAD2);
static struct bt_uuid_16 data_uuid = BT_UUID_INIT_16(0xFAD3);

static atomic_t emg_subscribed;
/* Odd generations are active. Each start/stop invalidates old packets. */
static atomic_t stream_generation;
static bool rhs_ready;

static const struct gpio_dt_spec lt3471_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), lt3471_en_gpios);
static const struct gpio_dt_spec rhs2116_stim_en =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rhs2116_stim_en_gpios);
static const struct spi_dt_spec  rhs_spi = RHS2116_SPI_DT_SPEC_GET(DT_NODELABEL(rhs2116));
static rhs2116_handle_t rhs;

struct emg_packet {
	atomic_val_t generation;
	uint8_t bytes[EMG_PACKET_SIZE];
};

K_MSGQ_DEFINE(emg_packets, sizeof(struct emg_packet), 4, 4);

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xde, 0xfa),
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static const struct bt_data sd[] = {
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xde, 0xfa),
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

static int json_int(const char *json, const char *key, int fallback)
{
	char pattern[24];
	int pattern_len;
	const char *value;

	pattern_len = snprintf(pattern, sizeof(pattern), "\"%s\":", key);
	if (pattern_len <= 0 || pattern_len >= (int)sizeof(pattern)) {
		return fallback;
	}
	value = strstr(json, pattern);
	if (value == NULL) {
		return fallback;
	}
	value += pattern_len;
	while (*value == ' ') {
		value++;
	}
	return (int)strtol(value, NULL, 10);
}

static void send_response(struct bt_conn *conn, int cmd, int req, const char *extra)
{
	char response[96];
	int len;

	if (!bt_gatt_is_subscribed(conn, RESP_ATTR, BT_GATT_CCC_NOTIFY)) {
		return;
	}
	len = snprintf(response, sizeof(response), "{\"cmd\":%d,\"req\":%d%s}", cmd, req,
		       extra != NULL ? extra : "");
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

static ssize_t cmd_write_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	char cmd_buffer[160];
	int cmd;
	int req;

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

	cmd = json_int(cmd_buffer, "cmd", -1);
	req = json_int(cmd_buffer, "req", 0);

	switch (cmd) {
	case 8:
		/* The host always sends sr=1000; the whole data path assumes it. */
		if (json_int(cmd_buffer, "sr", 1000) != 1000) {
			send_response(conn, 8, req, ",\"ok\":0,\"error\":\"sr must be 1000\"");
		} else {
			send_response(conn, 8, req, ",\"ok\":1");
		}
		break;
	case 3:
		if (!rhs_ready) {
			send_response(conn, 3, req, ",\"ok\":0,\"error\":\"RHS2116 unavailable\"");
		} else if (bt_gatt_get_mtu(conn) < EMG_PACKET_SIZE + 3U) {
			send_response(conn, 3, req, ",\"ok\":0,\"error\":\"MTU too small\"");
		} else {
			set_streaming(true);
			send_response(conn, 3, req, ",\"ok\":1");
		}
		break;
	case 5:
		set_streaming(false);
		send_response(conn, 5, req, ",\"ok\":1");
		break;
	case 4:
		/*
		 * Heartbeat / time sync. The host counts a reply only when the
		 * JSON contains "req": 4, so keep that field for cmd=4.
		 */
		send_response(conn, 4, 4, ",\"ok\":1");
		break;
	case 7:
		send_response(conn, 7, req, ",\"sr\":1000,\"ch\":16,\"n\":10");
		break;
	default:
		send_response(conn, cmd, req, ",\"ok\":0,\"error\":\"unknown cmd\"");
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

static int initialize_rhs2116(void)
{
	int err;

	if (!gpio_is_ready_dt(&lt3471_en) || !gpio_is_ready_dt(&rhs2116_stim_en)) {
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&rhs2116_stim_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		return err;
	}
	err = gpio_pin_configure_dt(&lt3471_en, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		return err;
	}
	err = rhs2116_zephyr_bind(&rhs, &rhs_spi);
	if (err != 0) {
		return err;
	}

	err = gpio_pin_set_dt(&lt3471_en, 1);
	if (err != 0) {
		return err;
	}
	k_sleep(K_MSEC(LT3471_STARTUP_DELAY_MS));

	err = rhs2116_init(&rhs);
	if (err != 0) {
		int power_err = gpio_pin_set_dt(&lt3471_en, 0);

		if (power_err != 0) {
			LOG_ERR("LT3471 disable failed (%d)", power_err);
		}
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

static void sampler_thread_fn(void *p1, void *p2, void *p3)
{
	struct emg_packet packet = {.bytes = {EMG_PACKET_HEADER}};
	rhs2116_sample_t samples[EMG_CHANNELS];
	uint64_t next_us = k_ticks_to_us_floor64(k_uptime_ticks());
	size_t count = 0;
	bool missed = false;
	bool spi_error = false;
	bool queue_full = false;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		next_us += EMG_SAMPLE_PERIOD_US;
		k_sleep(K_TIMEOUT_ABS_US(next_us));
		uint64_t tick = k_ticks_to_us_floor64(k_uptime_ticks());
		uint64_t skipped = tick > next_us ? (tick - next_us) / EMG_SAMPLE_PERIOD_US : 0;
		atomic_val_t generation = atomic_get(&stream_generation);

		/* Use absolute time so rounding the 1 ms interval to RTC ticks
		 * does not accumulate, and never perform catch-up scans.
		 */
		next_us += skipped * EMG_SAMPLE_PERIOD_US;
		if (generation != packet.generation) {
			packet.generation = generation;
			count = 0;
			missed = false;
			spi_error = false;
			queue_full = false;
		}
		if (!stream_is_active(generation)) {
			count = 0;
			continue;
		}
		if (skipped != 0) {
			count = 0;
			if (!missed) {
				LOG_WRN("RHS2116 sampling missed at least one period");
				missed = true;
			}
		}

		int err = rhs2116_read_channels(&rhs, false, samples);

		if (err != 0) {
			count = 0;
			if (!spi_error) {
				LOG_WRN("RHS2116 sampling failed (%d)", err);
				spi_error = true;
			}
			continue;
		}

		encode_sample(&packet.bytes[1 + count * EMG_RECORD_SIZE], tick, samples);
		if (++count == EMG_SAMPLES_PER_NOTIFICATION) {
			count = 0;
			if (k_msgq_put(&emg_packets, &packet, K_NO_WAIT) != 0 && !queue_full) {
				LOG_WRN("FAD3 queue full; dropping samples");
				queue_full = true;
			}
		}
	}
}

static void sender_thread_fn(void *p1, void *p2, void *p3)
{
	struct emg_packet packet;
	atomic_val_t generation = 0;
	bool sent = false;
	bool failed = false;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		k_msgq_get(&emg_packets, &packet, K_FOREVER);
		atomic_val_t active = atomic_get(&stream_generation);

		if (packet.generation != active || !stream_is_active(active)) {
			continue;
		}
		if (active != generation) {
			generation = active;
			sent = false;
			failed = false;
		}

		int err = bt_gatt_notify(NULL, DATA_ATTR, packet.bytes, sizeof(packet.bytes));

		if (err == 0 && !sent) {
			LOG_INF("First FAD3 notification: %u bytes", EMG_PACKET_SIZE);
			sent = true;
		} else if (err != 0 && !failed) {
			LOG_WRN("FAD3 notify failed (%d)", err);
			failed = true;
		}
	}
}

K_THREAD_STACK_DEFINE(sampler_stack, 2048);
K_THREAD_STACK_DEFINE(sender_stack, 2048);
static struct k_thread sampler_thread;
static struct k_thread sender_thread;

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

static void connected(struct bt_conn *conn, uint8_t err)
{
	int ret;

	if (err != 0U) {
		LOG_ERR("connection failed (0x%02x)", err);
		return;
	}
	LOG_INF("connected");

	ret = bt_conn_le_data_len_update(conn, BT_LE_DATA_LEN_PARAM_MAX);
	if (ret != 0) {
		LOG_WRN("data length update failed (%d)", ret);
	}

	ret = bt_conn_le_phy_update(conn, BT_CONN_LE_PHY_PARAM_2M);
	if (ret != 0) {
		LOG_WRN("2M PHY request failed (%d)", ret);
	}

	ret = bt_conn_le_param_update(conn, BT_LE_CONN_PARAM(6, 12, 0, 400));
	if (ret != 0) {
		LOG_WRN("connection interval request failed (%d)", ret);
	}

	ret = bt_gatt_exchange_mtu(conn, &mtu_params);
	if (ret != 0) {
		LOG_WRN("MTU exchange request failed (%d)", ret);
	}
}

static void advertise(struct k_work *work)
{
	ARG_UNUSED(work);

	int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

	if (err != 0) {
		LOG_ERR("Advertising start failed (%d)", err);
	}
}

K_WORK_DEFINE(advertise_work, advertise);

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(conn);

	set_streaming(false);
	atomic_set(&emg_subscribed, 0);
	LOG_INF("Disconnected (0x%02x)", reason);
}

static void recycled(void)
{
	k_work_submit(&advertise_work);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = recycled,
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
		k_thread_create(&sender_thread, sender_stack, K_THREAD_STACK_SIZEOF(sender_stack),
				sender_thread_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(7), 0, K_NO_WAIT);
	}

	k_work_submit(&advertise_work);
	return 0;
}
