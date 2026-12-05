#include "ble.h"
#include "rhs2116.h"

#include <stdbool.h>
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

#include "task.h"

LOG_MODULE_REGISTER(task_sample, LOG_LEVEL_INF);

typedef enum {
	EMG_SAMPLE_STOPPED = 0,
	EMG_SAMPLE_RUNNING = 1,
} emg_sample_status_t;

static atomic_t sample_status = ATOMIC_INIT(EMG_SAMPLE_STOPPED);
static atomic_t sample_version = ATOMIC_INIT(0);

K_THREAD_STACK_DEFINE(sampler_stack, 2048);
static struct k_thread sampler_thread;

K_TIMER_DEFINE(emg_sample_timer, NULL, NULL);
/* 将请求的采样周期取整到最接近的系统时钟节拍。 */
static void sample_timer_start(uint32_t rate)
{
	if(rate <= 0){
		LOG_WRN("sample rate must >= 0");
	}
	LOG_INF("sample timer frequency: %u Hz",rate);

	k_timeout_t period = K_TICKS(DIV_ROUND_CLOSEST(CONFIG_SYS_CLOCK_TICKS_PER_SEC, rate));
	k_timer_start(&emg_sample_timer, period, period);
}

static void sample_timer_stop()
{
	LOG_INF("sample timer stop");

	k_timer_stop(&emg_sample_timer);
}

#if BCI_MOCK_RHS2116
static void fill_mock_samples(
	uint64_t sample_index,
	rhs2116_sample_t samples[EMG_CHANNELS])
{
	static const int16_t sine_lut[] = {
		0, 195, 383, 556, 707, 831, 924, 981,
		1000, 981, 924, 831, 707, 556, 383, 195,
		0, -195, -383, -556, -707, -831, -924, -981,
		-1000, -981, -924, -831, -707, -556, -383, -195,
	};

	for (size_t ch = 0; ch < EMG_CHANNELS; ++ch) {
		uint32_t phase = (uint32_t)(
			(sample_index + ch * MOCK_SINE_PERIOD_SAMPLES / EMG_CHANNELS) %
			MOCK_SINE_PERIOD_SAMPLES);
		uint32_t lut_phase = phase * ARRAY_SIZE(sine_lut);
		uint32_t lut_index = lut_phase / MOCK_SINE_PERIOD_SAMPLES;
		uint32_t fraction = lut_phase % MOCK_SINE_PERIOD_SAMPLES;
		int32_t lower = sine_lut[lut_index];
		int32_t upper = sine_lut[(lut_index + 1U) % ARRAY_SIZE(sine_lut)];
		int32_t sine = lower +
			(upper - lower) * (int32_t)fraction / MOCK_SINE_PERIOD_SAMPLES;

		samples[ch].ac = (uint16_t)(32768 + sine * 16);
		samples[ch].dc = 0U;
	}
}
#endif

/* 每次扫描生成一条大端记录：8 字节时间戳、2 字节通道数和 16 路 AC 值。 */
static void sample_encode(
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

void task_sample_set_running(bool running)
{
	atomic_set(&sample_status, running ? EMG_SAMPLE_RUNNING : EMG_SAMPLE_STOPPED);
	atomic_inc(&sample_version);
}

void task_sample_restart(void)
{
	atomic_inc(&sample_version);
}

bool task_sample_packet_is_current(atomic_val_t packet_version)
{
	return atomic_get(&sample_status) == EMG_SAMPLE_RUNNING &&
		packet_version == atomic_get(&sample_version);
}

static void sampler_thread_fn(void *p1, void *p2, void *p3)
{
	emg_packet_t packet = {.bytes = {EMG_PACKET_HEADER}};
	rhs2116_sample_t samples[EMG_CHANNELS];

	uint64_t sample_start_us = k_ticks_to_us_floor64(k_uptime_ticks());
	
	uint32_t emg_filter_current = EMG_DEFAULT_FILTER;
	uint32_t emg_config_current = atomic_get(&emg_config);
	uint32_t emg_config_rate_current  = emg_config_current & EMG_RATE_MASK;
	size_t   packet_count = 0;
	uint32_t sample_index = 0;

	uint32_t sample_success_num     = 0;
	uint32_t sample_error_num       = 0;
	uint32_t sample_queue_drops_num = 0;

	/* 统计 */
	uint64_t the_longest_scan_us = 0;
	uint32_t missed_periods  = 0;
	uint64_t thread_start_us = 0;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	/* 设置采样周期 */
	sample_timer_start(EMG_DEFAULT_SAMPLE_RATE_HZ);
	thread_start_us = k_ticks_to_us_floor64(k_uptime_ticks());
	for (;;) {
		int err = 0;

		/* 阻塞等待定时器，返回值是定时器到期次数 */
		uint32_t expirations = k_timer_status_sync(&emg_sample_timer);
		
		/* 得到当前时间戳us*/
		uint64_t current_us                 = k_ticks_to_us_floor64(k_uptime_ticks());
		atomic_val_t packet_version_current = atomic_get(&sample_version);
		emg_sample_status_t status =
			(emg_sample_status_t)atomic_get(&sample_status);
		
		/* 读取配置参数 */
		uint32_t emg_filter_req = atomic_get(&emg_filter);
		uint32_t emg_config_req = atomic_get(&emg_config);
		uint32_t emg_config_rate_req = emg_config_req & EMG_RATE_MASK;
		
		/* 配置参数更新 */
		if (emg_config_req != emg_config_current) {
			emg_config_current = emg_config_req;
			packet_count = 0;
		}

		/* 采样率变化时重启周期定时器，并从新的时间起点计算采样记录 */
		if (emg_config_rate_current != emg_config_rate_req) {
			emg_config_rate_current = emg_config_rate_req;
			sample_start_us = current_us;

			sample_index    = 0;
			packet_count = 0;
			thread_start_us = current_us;
			sample_success_num     = 0;
			sample_error_num       = 0;
			sample_queue_drops_num = 0;
			the_longest_scan_us    = 0;

			sample_timer_stop();
			sample_timer_start(emg_config_rate_current);
			
			continue;
		} else {
			sample_index += expirations;
		}

		/* 判断滤波设置是否过期 */
		if (emg_filter_current != emg_filter_req) {
			packet_count = 0;
#if BCI_MOCK_RHS2116
			emg_filter_current = emg_filter_req;
#else
			err = rhs2116_set_filter(emg_filter_req);
			if(err != 0){
				emg_filter_current = EMG_DEFAULT_FILTER;
				LOG_WRN("failed to set filter");
			}else{
				emg_filter_current = emg_filter_req;
			}
#endif
		}

		/* 采集已停止时，本轮先不采样 */
		if (status == EMG_SAMPLE_STOPPED) {
			continue;
		}

		/* 识别当前正在组装的数据包是否属于旧一轮采集 */
		if (packet_version_current != packet.version) {
			packet.version  = packet_version_current;
			sample_start_us = current_us;
			sample_index = 0;
			packet_count = 0;
		}

#if 1
		/* 打印统计信息 */
		if (current_us - thread_start_us >= USEC_PER_SEC) {
			atomic_val_t current_ok        = get_bt_fad3_send_ok_num();
			atomic_val_t current_error     = get_bt_fad3_send_error_num();
			atomic_val_t current_completed = get_bt_fad3_send_completed_num();

			LOG_INF("success=%u error=%u missed=%u max=%llu drop=%u ok=%ld completed=%ld notify_err=%ld",
				sample_success_num,
				sample_error_num, 
				missed_periods, 

				(unsigned long long)the_longest_scan_us,
				sample_queue_drops_num,

				current_ok,
				current_completed, 
				current_error);

			thread_start_us = current_us;
			sample_success_num = 0;
			missed_periods     = 0;
			sample_error_num   = 0;
			sample_queue_drops_num = 0;
			the_longest_scan_us    = 0;
		}
#endif

		/* 错过的定时器回调次数 */
		uint32_t skipped = expirations - 1;
		if (skipped != 0) {
			missed_periods += skipped;
			LOG_WRN("sampling missed period: %d", missed_periods);
		}

		uint64_t sample_start_us = k_cyc_to_us_ceil64(k_cycle_get_32());

#if BCI_MOCK_RHS2116
		fill_mock_samples(sample_index, samples);
#else
		err = rhs2116_read_channels_flags(&rhs, emg_config_current & ~EMG_RATE_MASK, samples);
		if (err != 0) {
			++sample_error_num;
			LOG_WRN("RHS2116 sampling failed (%d)", err);
			continue;
		}
#endif
		++sample_success_num;

		/* 记录这次采样的us时间戳 */
		uint64_t sample_stop_us = k_cyc_to_us_ceil64(k_cycle_get_32());

		/* 计算采样所需时间 */
		uint64_t sample_elapsed_us = sample_stop_us - sample_start_us;
		the_longest_scan_us = MAX(the_longest_scan_us, sample_elapsed_us);
		
		/* 填入数据 */
		sample_encode(&packet.bytes[1 + packet_count * EMG_RECORD_SIZE], sample_stop_us, samples);
		
		/* 凑满 10 条记录才入队。队列已满时丢弃这一包，让采样线程继续运行。 */
		if (++packet_count == EMG_SAMPLES_PER_NOTIFICATION) {
			packet_count = 0;
			err = task_sample_submit_data(&packet);
			if (err != 0) {
				LOG_WRN("submit data failed (%d)", err);
				++sample_queue_drops_num;
			}
		}
	}
}

void task_sample_init(){
    k_thread_create(&sampler_thread, sampler_stack, K_THREAD_STACK_SIZEOF(sampler_stack),
			sampler_thread_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(5), 0,
			K_NO_WAIT);
}