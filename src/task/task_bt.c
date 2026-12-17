#include <zephyr/kernel.h>
#include <zephyr/bluetooth/att.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/data/json.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/mgmt/mcumgr/transport/smp_bt.h>

#include <stdio.h>
#include <string.h>

#include "task.h"

LOG_MODULE_REGISTER(task_bt, LOG_LEVEL_INF);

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
    [FADE_FIELD_CMD]           = JSON_OBJ_DESCR_PRIM(struct fade_command,   cmd, JSON_TOK_NUMBER),
    [FADE_FIELD_REQ]           = JSON_OBJ_DESCR_PRIM(struct fade_command,   req, JSON_TOK_NUMBER),
    [FADE_FIELD_RATE]          = JSON_OBJ_DESCR_PRIM(struct fade_command,    sr, JSON_TOK_NUMBER),
    [FADE_FIELD_UPDATE]        = JSON_OBJ_DESCR_PRIM(struct fade_command,     u, JSON_TOK_TRUE),
    [FADE_FIELD_CLEAR_MONITOR] = JSON_OBJ_DESCR_PRIM(struct fade_command,     m, JSON_TOK_TRUE),
    [FADE_FIELD_DC]            = JSON_OBJ_DESCR_PRIM(struct fade_command,     d, JSON_TOK_TRUE),
    [FADE_FIELD_RESET_DSP]     = JSON_OBJ_DESCR_PRIM(struct fade_command,     h, JSON_TOK_TRUE),
    [FADE_FIELD_LOWER]         = JSON_OBJ_DESCR_PRIM(struct fade_command,    lb, JSON_TOK_NUMBER),
    [FADE_FIELD_UPPER]         = JSON_OBJ_DESCR_PRIM(struct fade_command,    ub, JSON_TOK_NUMBER),
    [FADE_FIELD_DSP]           = JSON_OBJ_DESCR_PRIM(struct fade_command,   dsp, JSON_TOK_TRUE),
    [FADE_FIELD_DSP_CUTOFF]    = JSON_OBJ_DESCR_PRIM(struct fade_command, dspCf, JSON_TOK_NUMBER),
};

/* 保持最多缓存 12 个完整通知包对应的采样记录。 */
K_MSGQ_DEFINE(emg_samples, sizeof(emg_sample_t),
	      12U * EMG_SAMPLES_PER_NOTIFICATION, 4);
#define EMG_TX_MAX_INFLIGHT 8

static emg_packet_t emg_tx_packet;
static size_t emg_tx_packet_count;
static uint64_t emg_tx_first_timestamp_us;
static uint64_t emg_tx_last_timestamp_us;
static bool emg_tx_packet_ready;
static atomic_t emg_tx_partial_count = ATOMIC_INIT(0);
static atomic_t emg_tx_retry_waiting = ATOMIC_INIT(0);

static void emg_send_work_cb(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(emg_send_work, emg_send_work_cb);

static bool emg_tx_build_packet(void)
{
	emg_sample_t sample;

	while (k_msgq_get(&emg_samples, &sample, K_NO_WAIT) == 0) {
		if (!task_sample_version_is_current(sample.version)) {
			emg_tx_packet_count = 0;
			atomic_clear(&emg_tx_partial_count);
			continue;
		}

		if (emg_tx_packet_count != 0U &&
		    (sample.version != emg_tx_packet.version ||
		     sample.timestamp_us <= emg_tx_last_timestamp_us ||
		     sample.timestamp_us - emg_tx_first_timestamp_us > UINT16_MAX)) {
			emg_tx_packet_count = 0;
			atomic_clear(&emg_tx_partial_count);
		}

		if (emg_tx_packet_count == 0U) {
			emg_tx_packet.version = sample.version;
			emg_tx_packet.bytes[0] = EMG_PACKET_HEADER;
			emg_tx_first_timestamp_us = sample.timestamp_us;
			sys_put_be24((uint32_t)(sample.timestamp_us & 0xffffffU),
				     &emg_tx_packet.bytes[1]);
		} else {
			sys_put_be16((uint16_t)(sample.timestamp_us - emg_tx_first_timestamp_us),
				     &emg_tx_packet.bytes[4U + (emg_tx_packet_count - 1U) * 2U]);
		}

		uint8_t *adc = &emg_tx_packet.bytes[EMG_ADC_OFFSET +
						  emg_tx_packet_count * EMG_CHANNELS * 2U];
		for (size_t ch = 0; ch < EMG_CHANNELS; ++ch) {
			sys_put_be16(sample.channels[ch].ac, &adc[ch * 2U]);
		}
		emg_tx_last_timestamp_us = sample.timestamp_us;
		++emg_tx_packet_count;
		atomic_set(&emg_tx_partial_count, emg_tx_packet_count);

		if (emg_tx_packet_count == EMG_SAMPLES_PER_NOTIFICATION) {
			emg_tx_packet_count = 0;
			atomic_clear(&emg_tx_partial_count);
			return true;
		}
	}

	return false;
}

/* 订阅状态由蓝牙回调更新，采样线程和发送任务共同读取。 */
atomic_t emg_config = ATOMIC_INIT(EMG_DEFAULT_SAMPLE_RATE_HZ | RHS2116_FLAG_UPDATE |
				  RHS2116_FLAG_CLEAR_MONITOR | RHS2116_FLAG_DC);
atomic_t emg_filter = ATOMIC_INIT(EMG_DEFAULT_FILTER);

atomic_t emg_is_subscribed;/* 订阅 emg 数据标志位 */

static atomic_t bt_fad3_send_ok = ATOMIC_INIT(0);
static atomic_t bt_fad3_send_error = ATOMIC_INIT(0);
static atomic_t bt_fad3_send_completed = ATOMIC_INIT(0);
static atomic_t bt_fad3_send_inflight = ATOMIC_INIT(0);

static void emg_tx_release_slot(void)
{
	atomic_val_t inflight;

	do {
		inflight = atomic_get(&bt_fad3_send_inflight);
		if (inflight <= 0) {
			return;
		}
	} while (!atomic_cas(&bt_fad3_send_inflight, inflight, inflight - 1));
}

/* uuid 描述 */
static struct bt_uuid_16 service_uuid = BT_UUID_INIT_16(0xFADE);
static struct bt_uuid_16 cmd_uuid     = BT_UUID_INIT_16(0xFAD1);
static struct bt_uuid_16 resp_uuid    = BT_UUID_INIT_16(0xFAD2);
static struct bt_uuid_16 data_uuid    = BT_UUID_INIT_16(0xFAD3);

static ssize_t cmd_write_cb(
	struct bt_conn *conn, 
	const struct bt_gatt_attr *attr,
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


static uint32_t update_flag(uint32_t config, uint32_t flag, bool enabled)
{
	return enabled ? config | flag : config & ~flag;
}

static const char *flag_as_json(uint32_t config, uint32_t flag)
{
	return (config & flag) ? "true" : "false";
}


static void emg_ccc_changed(
	const struct bt_gatt_attr *attr, 
	uint16_t value)
{
	ARG_UNUSED(attr);

	atomic_set(&emg_is_subscribed, (value & BT_GATT_CCC_NOTIFY) != 0U);
	
	LOG_INF("FAD3 notifications %s", atomic_get(&emg_is_subscribed) ? "enabled" : "disabled");
}

static void send_response(struct bt_conn *conn, int cmd, int req, bool success, const char *extra)
{
	int len;
	char response[256];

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
				LOG_INF("receive sr:%d",request.sr);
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

            /* 配置或者滤波器配置修改 */
			if (config_changed || filter_changed) {
            	task_sample_restart();
			}

			snprintf(extra, sizeof(extra), ",\"data\":\"\",\"sr\":%u",
				(unsigned int)(config & EMG_RATE_MASK));
			send_response(conn, 8, request.req, true, extra);
			break;
		}

		/* 开始采集前检查芯片是否就绪，以及 ATT MTU 能否容纳完整通知。 */
		case 3:
			// if (!rhs_ready && !BCI_MOCK_RHS2116) {
			// 	send_response(conn, 3, request.req, false,
			// 			",\"data\":\"\",\"error\":\"rhs2116 unavailable\"");
			// } else 
            if (bt_gatt_get_mtu(conn) < EMG_PACKET_SIZE + 3U) {
				send_response(conn, 3, request.req, false,
						",\"data\":\"\",\"error\":\"MTU too small\"");
			} else {
				bt_log_link(conn);
				task_sample_set_running(true);
				send_response(conn, 3, request.req, true, ",\"data\":\"\"");
			}
			break;
		
        /* 停止数据流。采样线程会在下一次定时器唤醒时看到新状态。 */
		case 5:
			task_sample_set_running(false);
			send_response(conn, 5, request.req, true, ",\"data\":\"\"");
			break;
		
        /* 心跳配置 TODO 根据上位机发送来的时间戳，在初始化时对时，取平均时间 */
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

/* 蓝牙通知的完成回调 */
static void fad3_send_cb(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(user_data);

	atomic_inc(&bt_fad3_send_completed);
	emg_tx_release_slot();
	if (atomic_get(&emg_tx_retry_waiting)) {
		k_work_reschedule(&emg_send_work, K_NO_WAIT);
	} else {
		k_work_schedule(&emg_send_work, K_NO_WAIT);
	}
}

static void emg_send_work_cb(struct k_work *work)
{
	atomic_clear(&emg_tx_retry_waiting);

	if (atomic_get(&emg_is_subscribed) == 0) {
		k_msgq_purge(&emg_samples);
		emg_tx_packet_count = 0;
		emg_tx_packet_ready = false;
		atomic_clear(&emg_tx_partial_count);
		return;
	}

	while (atomic_get(&bt_fad3_send_inflight) < EMG_TX_MAX_INFLIGHT) {
		if (atomic_get(&emg_is_subscribed) == 0) {
			k_msgq_purge(&emg_samples);
			emg_tx_packet_count = 0;
			emg_tx_packet_ready = false;
			atomic_clear(&emg_tx_partial_count);
			return;
		}

		if (!emg_tx_packet_ready) {
			emg_tx_packet_ready = emg_tx_build_packet();
			if (!emg_tx_packet_ready) {
				return;
			}
		}

		if (!task_sample_version_is_current(emg_tx_packet.version)) {
			emg_tx_packet_ready = false;
			emg_tx_packet_count = 0;
			atomic_clear(&emg_tx_partial_count);
			continue;
		}

		struct bt_gatt_notify_params params = {
			.attr = DATA_ATTR,
			.data = emg_tx_packet.bytes,
			.len  = sizeof(emg_tx_packet.bytes),
			.func = fad3_send_cb,
		};

		atomic_inc(&bt_fad3_send_inflight);
		int err = bt_gatt_notify_cb(NULL, &params);
		if (err == 0) {
			atomic_inc(&bt_fad3_send_ok);
			emg_tx_packet_ready = false;
			continue;
		}

		emg_tx_release_slot();
		LOG_WRN("bt_gatt_notify_cb failed: %d", err);
		atomic_inc(&bt_fad3_send_error);

		if (err == -ENOMEM || err == -ENOBUFS || err == -EAGAIN) {
			atomic_set(&emg_tx_retry_waiting, 1);
			k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(15));
			return;
		}
		emg_tx_packet_ready = false;
	}
}

void user_bt_connected_cb(void){

}

void user_bt_disconnected_cb(void){
	task_sample_set_running(false);
	atomic_clear(&emg_is_subscribed);
	atomic_clear(&bt_fad3_send_inflight);
}

int emg_tx_submit(const emg_sample_t *sample)
{
	int err = k_msgq_put(&emg_samples, sample, K_NO_WAIT);
	if (err != 0) {
		return err;
	}

	if (atomic_get(&bt_fad3_send_inflight) < EMG_TX_MAX_INFLIGHT &&
	    !atomic_get(&emg_tx_retry_waiting) &&
	    k_msgq_num_used_get(&emg_samples) +
		    atomic_get(&emg_tx_partial_count) >= EMG_SAMPLES_PER_NOTIFICATION) {
		k_work_schedule(&emg_send_work, K_NO_WAIT);
	}
	return 0;
}

atomic_val_t get_bt_fad3_send_ok_num(){
	return atomic_get(&bt_fad3_send_ok);
}

atomic_val_t get_bt_fad3_send_error_num(){
	return atomic_get(&bt_fad3_send_error);
}

atomic_val_t get_bt_fad3_send_completed_num(){
	return atomic_get(&bt_fad3_send_completed);
}
