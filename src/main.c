#include "ble.h"
#include "rhs2116.h"

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/att.h>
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
#include <zephyr/sys/printk.h>

#include <stdio.h>
#include <string.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define BCI_MOCK_RHS2116 1

BUILD_ASSERT(EMG_PACKET_SIZE == 421U, "FAD3 notification must be 421 bytes");

static struct bt_uuid_16 service_uuid = BT_UUID_INIT_16(0xFADE);
static struct bt_uuid_16 cmd_uuid     = BT_UUID_INIT_16(0xFAD1);
static struct bt_uuid_16 resp_uuid    = BT_UUID_INIT_16(0xFAD2);
static struct bt_uuid_16 data_uuid    = BT_UUID_INIT_16(0xFAD3);

/* 订阅状态由蓝牙回调更新，采样线程和发送任务共同读取。 */
static atomic_t emg_config = ATOMIC_INIT(EMG_DEFAULT_SAMPLE_RATE_HZ | RHS2116_FLAG_UPDATE |
				       RHS2116_FLAG_CLEAR_MONITOR | RHS2116_FLAG_DC);
static atomic_t emg_filter = ATOMIC_INIT(EMG_DEFAULT_FILTER);
static bool rhs_ready;

struct emg_packet {
	atomic_val_t generation;
	uint8_t bytes[EMG_PACKET_SIZE];
};

/* 采样线程把整包复制到队列，蓝牙工作任务从队列取包发送。 */
K_MSGQ_DEFINE(emg_packets, sizeof(struct emg_packet), 12, 4);
static atomic_t fad3_submitted;
static atomic_t fad3_completed;
static atomic_t fad3_failed;
static void send_emg_packet(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(emg_send_work, send_emg_packet);

static ssize_t cmd_write_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    const void *buf, uint16_t len, uint16_t offset, uint8_t flags);
static void emg_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value);

/* FAD1 接收命令，FAD2 通知命令结果，FAD3 通知采集数据。 */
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

/* 描述 JSON 字段与 C 结构体成员的对应关系。 */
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

static ssize_t cmd_write_cb(
	struct bt_conn *conn, 
	const struct bt_gatt_attr *attr,
	const void *buf, 
	uint16_t len, 
	uint16_t offset, 
	uint8_t flags)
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
	/* 只更新命令中出现的字段，由采样线程把新的滤波配置写入芯片。 */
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
	/* 开始采集前检查芯片是否就绪，以及 ATT MTU 能否容纳完整通知。 */
	case 3:
		if (!rhs_ready && !BCI_MOCK_RHS2116) {
			send_response(conn, 3, request.req, false,
				      ",\"data\":\"\",\"error\":\"RHS2116 unavailable\"");
		} else if (bt_gatt_get_mtu(conn) < EMG_PACKET_SIZE + 3U) {
			send_response(conn, 3, request.req, false,
				      ",\"data\":\"\",\"error\":\"MTU too small\"");
		} else {
			bt_log_link(conn);
			set_streaming(true);
			send_response(conn, 3, request.req, true, ",\"data\":\"\"");
		}
		break;
	/* 停止数据流。采样线程会在下一次定时器唤醒时看到新状态。 */
	case 5:
		set_streaming(false);
		send_response(conn, 5, request.req, true, ",\"data\":\"\"");
		break;
	case 4:
		/* Keep req=4 for the existing host heartbeat. */
		send_response(conn, 4, 4, true, ",\"data\":\"\"");
		break;
	/* 读取当前配置，同时保留上位机使用的 JSON 字符串字段。 */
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

/* 只有收到开始命令且上位机订阅了 FAD3，采样线程才读取数据。 */
static bool stream_is_active(atomic_val_t generation)
{
	return (generation & 1) != 0 && atomic_get(&emg_subscribed) != 0;
}

/* 每次扫描生成一条大端记录：8 字节时间戳、2 字节通道数和 16 路 AC 值。 */
static void encode_sample(
	uint8_t *record, 
	uint64_t us, 
	const rhs2116_sample_t samples[EMG_CHANNELS])
{
	sys_put_be64(us, record);
	sys_put_be16(EMG_CHANNELS, record + 8);
	for (size_t ch = 0; ch < EMG_CHANNELS; ++ch) {
		sys_put_be16(samples[ch].ac, record + 10 + 2 * ch);
	}
}

#if BCI_MOCK_RHS2116
static void fill_mock_samples(uint64_t sample_index,
			      rhs2116_sample_t samples[EMG_CHANNELS])
{
	for (size_t ch = 0; ch < EMG_CHANNELS; ++ch) {
		uint32_t phase = (uint32_t)((sample_index + ch * 7U) % 100U);
		uint32_t triangle = phase < 50U ? phase : 100U - phase;

		samples[ch].ac = (uint16_t)(ch * 2048U + triangle * 32U);
		samples[ch].dc = 0U;
	}
}
#endif

K_TIMER_DEFINE(emg_sample_timer, NULL, NULL);

/* 将请求的采样周期取整到最接近的系统时钟节拍。 */
static void start_sample_timer(uint32_t rate)
{
	k_timeout_t period = K_TICKS(DIV_ROUND_CLOSEST(CONFIG_SYS_CLOCK_TICKS_PER_SEC, rate));

	k_timer_start(&emg_sample_timer, period, period);
}

static void sampler_thread_fn(void *p1, void *p2, void *p3)
{
	struct emg_packet packet = {.bytes = {EMG_PACKET_HEADER}};
	rhs2116_sample_t samples[EMG_CHANNELS];

	uint64_t sample_epoch_us = k_ticks_to_us_floor64(k_uptime_ticks());
	uint64_t start_us = 0;
	uint64_t sample_index = 0;
	
	uint32_t config = atomic_get(&emg_config);
	uint32_t applied_filter = EMG_DEFAULT_FILTER;
	uint32_t rate = config & EMG_RATE_MASK;
	size_t   count = 0;
	uint32_t scans = 0;
	uint32_t missed_periods = 0;
	uint32_t spi_errors = 0;
	uint32_t queue_drops = 0;
	uint32_t the_longest_scan_us = 0;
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
	start_us = k_ticks_to_us_floor64(k_uptime_ticks());
	for (;;) {
		int err = 0;
		uint32_t expirations      = k_timer_status_sync(&emg_sample_timer); /* 阻塞等待定时器，返回值是定时器到期次数 */
		uint64_t current_us       = k_ticks_to_us_floor64(k_uptime_ticks());      /* 得到当前时间戳us*/
		atomic_val_t generation   = atomic_get(&stream_generation);
		
		/* 读取配置参数 */
		uint32_t emg_config_req = atomic_get(&emg_config);
		uint32_t emg_filter_req = atomic_get(&emg_filter);
		uint32_t requested_rate = emg_config_req & EMG_RATE_MASK;

		bool rate_changed = (requested_rate != rate);

		/* 配置参数更新 */
		if (emg_config_req != config) {
			config = emg_config_req;
			count = 0;
		}

		/* 采样率变化时重启周期定时器，并从新的时间起点计算采样记录 */
		if (rate_changed) {
			rate            = requested_rate;
			sample_epoch_us = current_us;
			sample_index    = 0;
			start_sample_timer(rate);
		} else {
			sample_index += expirations;
		}

		uint32_t skipped = expirations - 1;

		/* 识别当前正在组装的数据包是否属于旧一轮采集 */
		if (generation != packet.generation) {
			packet.generation = generation;
			sample_epoch_us = current_us;
			sample_index = 0;
			count = 0;
			missed = false;
			spi_error = false;
			queue_full = false;
		}

		/* 采样率刚改变，或当前数据流未激活时，本轮先不采样 */
		if (rate_changed || !stream_is_active(generation)) {
			count = 0;
			start_us = current_us;
			scans = 0;
			missed_periods = 0;
			spi_errors = 0;
			queue_drops = 0;
			the_longest_scan_us = 0;
			last_submitted = atomic_get(&fad3_submitted);
			last_completed = atomic_get(&fad3_completed);
			last_failed    = atomic_get(&fad3_failed);
			continue;
		}

		/* 打印统计信息 */
		if (current_us - start_us >= USEC_PER_SEC) {
			atomic_val_t submitted = atomic_get(&fad3_submitted);
			atomic_val_t completed = atomic_get(&fad3_completed);
			atomic_val_t failed = atomic_get(&fad3_failed);
			unsigned int elapsed_ms = (current_us - start_us) / USEC_PER_MSEC;

			LOG_INF("EMG %u ms: scans=%u missed=%u SPI errors=%u max scan=%u us; FAD3 queued=%u done=%u dropped=%u submit errors=%u",
				elapsed_ms, scans, missed_periods, spi_errors, the_longest_scan_us,
				(unsigned int)(submitted - last_submitted),
				(unsigned int)(completed - last_completed), queue_drops,
				(unsigned int)(failed - last_failed));
			start_us = current_us;
			scans = 0;
			missed_periods = 0;
			spi_errors = 0;
			queue_drops = 0;
			the_longest_scan_us = 0;
			last_submitted = submitted;
			last_completed = completed;
			last_failed = failed;
		}

		missed_periods += skipped;
		if (skipped != 0 && !missed) {
			LOG_WRN("RHS2116 sampling missed at least one period");
			missed = true;
		}

		uint32_t sample_start_tick = k_cycle_get_32();
		/* 在采样线程里更新滤波寄存器，避免蓝牙回调与采样同时访问 SPI。 */
		if (emg_filter_req != applied_filter) {
			count = 0;
#if BCI_MOCK_RHS2116
			applied_filter = emg_filter_req;
#else
			err = apply_emg_filter(emg_filter_req);
			applied_filter = err == 0 ? emg_filter_req : UINT32_MAX;
#endif
		}
		if (err == 0) {
#if BCI_MOCK_RHS2116
			fill_mock_samples(sample_index, samples);
#else
			err = rhs2116_read_channels_flags(&rhs, config & ~EMG_RATE_MASK, samples);
#endif
		}
		uint32_t sample_elapsed_us = k_cyc_to_us_ceil32(k_cycle_get_32() - sample_start_tick);
		
		/* 记录最大采样时间 */
		the_longest_scan_us = MAX(the_longest_scan_us, sample_elapsed_us);

		if (err != 0) {
			++spi_errors;
			if (!spi_error) {
				LOG_WRN("RHS2116 sampling failed (%d)", err);
				spi_error = true;
			}
			continue;
		}
		++scans;

		/*  记录采样的tick */
		uint64_t current_sample_us = sample_epoch_us + DIV_ROUND_UP(sample_index * USEC_PER_SEC, rate);

		/* 填入数据 */
		encode_sample(&packet.bytes[1 + count * EMG_RECORD_SIZE], current_sample_us, samples);
		
		/* 凑满 10 条记录才入队。队列已满时丢弃这一包，让采样线程继续运行。 */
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

/* 蓝牙通知的完成回调用于更新计数，并继续处理等待发送的包。 */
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

	/* 先查看队首。蓝牙缓冲不足时留在队首，稍后重试。 */
	if (k_msgq_peek(&emg_packets, &packet) != 0) {
		return;
	}
	if (active != generation) {
		generation = active;
		sent = false;
		failed = false;
	}
	/* 只发送属于当前采集配置的包，过期的包会在下方出队。 */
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

int main(void)
{
#if defined(CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION)
	printk("bci firmware version: %s\n", CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION);
#endif

#if BCI_MOCK_RHS2116
	LOG_WRN("RHS2116 mock data enabled");
#else
	int err = init_rhs2116();
	rhs_ready = err == 0;
	if (!rhs_ready) {
		LOG_ERR("rhs2116 initialization failed (%d)", err);
	}
#endif

	app_bt_init();

	if (rhs_ready || BCI_MOCK_RHS2116) {
		k_thread_create(&sampler_thread, sampler_stack, K_THREAD_STACK_SIZEOF(sampler_stack),
				sampler_thread_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(5), 0,
				K_NO_WAIT);
	}

	/* 启动一次 BLE 广播启动任务 */
	app_bt_ad_start();
	return 0;
}