/**
 * @file playback.c
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-06
 * @note 振镜打点回放（playback）的实时输出引擎
 *        USB CDC → 帧解析 → playback_publish入帧槽 → output_task 定时器节拍驱动 DAC8562 输出 XY。
 * @copyright Copyright (c) 2026
 * 
 */
#include "playback.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>

#include "dac8562.h"
#include "laser_ctrl.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "esp_freertos_hooks.h"
#include "freertos/queue.h"
#include "freertos/task.h"


//目标打点节拍：每 40 µs 一个点，25 k 点 /s
enum {
    FRAME_SLOTS = 3,                // 三帧双缓冲 + 待发布：filling / pending / playing
    CACHE_POINTS = 32,              // 点本地缓存，减少跨大缓冲区反复读（PSRAM 友好）
    PERIOD_US = 40,                 // 输出节拍：25 kHz 打点周期
    OVERLOAD_WINDOW_US = 20000,     //滑动窗口监控过载，窗口内多次超时
    MAX_LATE_IN_WINDOW = 128,       //漏拍就判定系统异常
    MAX_IDLE_GAP_US = 250000,       //用来检测系统饿死：长时间进不了 FreeRTOS idle 钩子，代表高优先级任务占死 CPU
    REPORT_US = 5000000,            // 每 5 秒打印一次统计日志
    JITTER_BINS = 256,              //直方图统计桶，用来统计抖动、端到端延迟分布，方便看 P50、P99
    LATENCY_BINS = 1024,
};


typedef struct {
    galvo_point_t *points;          //点缓冲区指针、
    uint16_t count;                 //本帧有效点数
    uint32_t received_us;           //USB 收到这一帧的时间戳
    galvo_timing_t timing;
} track_frame_t;



typedef enum {
    PROTECT_NONE, PROTECT_MISSED, PROTECT_DEADLINE, PROTECT_SPI,
    PROTECT_OVERLOAD, PROTECT_IDLE, PROTECT_REASON_COUNT
} protection_reason_t;

static const char *const protection_names[] = {
    [PROTECT_NONE] = "none",
    [PROTECT_MISSED] = "missed",
    [PROTECT_DEADLINE] = "deadline",
    [PROTECT_SPI] = "spi",
    [PROTECT_OVERLOAD] = "overload",
    [PROTECT_IDLE] = "idle",
};

typedef struct {
    uint32_t jitter[JITTER_BINS];
    uint32_t latency[LATENCY_BINS];
    uint32_t writes;
    uint32_t held;
    uint32_t missed;
    uint32_t max_missed_burst;
    uint32_t deadline;
    uint32_t spi_errors;
    uint32_t recoveries;
    uint32_t idle_yields;
    uint32_t max_period_us;
    uint32_t max_completion_us;
    uint32_t max_latency_us;
    uint32_t window_us;
    uint32_t protections[PROTECT_REASON_COUNT];
    uint32_t disarmed;
    uint32_t max_gate_us;
    uint32_t max_wake_us;
    uint32_t max_prepare_us;
    uint32_t max_dac_us;
    uint32_t max_post_us;
    uint32_t late_refills;
    uint32_t late_before_dac;
    uint32_t late_at_dac;
    uint32_t late_after_dac;
    protection_reason_t last_protection;
    bool marked;
    uint16_t point_count;
} output_stats_t;


static const char *TAG = "playback";

static track_frame_t slots[FRAME_SLOTS];//创建三块帧槽

static portMUX_TYPE frame_lock = portMUX_INITIALIZER_UNLOCKED;

static int filling = 0;                                                     //USB / 解析任务正在往里写点的槽
static atomic_uint frame_pending;
static int pending = -1;                                                    //已经写完、等待播放任务切换的帧；`-1` 代表没有待切换帧
static int playing = -1;                                                    //输出任务当前正在播放的槽
static atomic_uint received_bytes, published_frames, replaced_frames;       //原子变量，跨任务统计，不加锁也能安全计数（relaxed 顺序，只做统计）。
static QueueHandle_t stats_ready, stats_free;                               //统计双缓冲队列：一块正在打印，另一块留给输出任务继续填，避免打印日志阻塞实时输出
static output_stats_t stats_storage[2];
static portMUX_TYPE tick_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t last_alarm_us;                                     //定时器中断写、任务读：`alarm_sequence` 相当于节拍序号，用来识别漏拍。
static volatile uint32_t alarm_sequence;
static volatile uint32_t idle1_sequence;
static galvo_point_t point_cache[CACHE_POINTS];                             //片上小缓存，预取点，降低 PSRAM 抖动。

static atomic_uint last_xy;

uint32_t playback_last_xy(void)
{
    return atomic_load_explicit(&last_xy, memory_order_relaxed);
}

static uint32_t time_us(void)
{
    return (uint32_t)esp_timer_get_time();
}

/**
 * @brief 解析器调用它，拿到当前正在填充的缓冲区，解析出来的点直接写这块内存。
 * 
 * @return galvo_point_t* 
 */
galvo_point_t *playback_write_buffer(void)
{
    return slots[filling].points;
}

/**
 * @brief 
 *     // USB 任务只写 filling。锁内转移所有权，DAC 正在读取的 playing 不会被回收。
 * @param count 
 * @param received_us 
 * @return galvo_point_t* 
 */
galvo_point_t *playback_publish(uint16_t count, uint32_t received_us, galvo_timing_t timing)
{
    //把 `count`、接收时间戳填入 `slots[filling]`
    slots[filling].count = count;
    slots[filling].received_us = received_us;
    slots[filling].timing = timing;

    //进入临界区 `frame_lock`，保证和输出任务 `take_pending` 互斥；
    portENTER_CRITICAL(&frame_lock);

    //如果 pending >= 0：已经有一个待播放帧，直接把旧 pending 变成新的 filling，旧 pending 被丢弃；流控策略：上位机发太快，新帧优先，旧 pending 丢掉；
    const bool replaced = pending >= 0;
    const int old_pending = pending;
    pending = filling;
    if (replaced) {
        filling = old_pending;
    } else {
        //如果没有 pending：遍历找一个既不是 playing、也不是 pending 的空闲槽作为新 filling；
        for (int i = 0; i < FRAME_SLOTS; ++i) {
            if (i != playing && i != pending) {
                filling = i;
                break;
            }
        }
    }
    atomic_store_explicit(&frame_pending, 1, memory_order_relaxed);
    portEXIT_CRITICAL(&frame_lock);

    //计数 +1，返回新 `filling` 给解析器，准备写下一帧
    if (count != 0) {
        atomic_fetch_add_explicit(&published_frames, 1, memory_order_relaxed);
    }

    if (replaced) {
        atomic_fetch_add_explicit(&replaced_frames, 1, memory_order_relaxed);
    }

    return slots[filling].points;
}

void playback_record_rx(size_t bytes)
{
    atomic_fetch_add_explicit(&received_bytes, bytes, memory_order_relaxed);
}

/**
 * @brief 输出任务调用：把 `pending` 交给 `playing`，把帧内容拷贝到局部变量 `frame`，pending 清 `-1`。
 * 
 * @param frame 
 * @return true 
 * @return false 
 * @note 返回 true`代表拿到新帧
 */
static bool take_pending(track_frame_t *frame)
{
    // 只有一条消费任务。原子标记用于跳过空轮询，槽位仍由锁保护。
    if (!atomic_load_explicit(&frame_pending, memory_order_relaxed)) {
        return false;
    }
    bool changed = false;
    //临界区保护，防止 USB 任务同时修改。
    portENTER_CRITICAL(&frame_lock);
    if (pending >= 0) {
        playing = pending;
        pending = -1;
        *frame = slots[playing];
        atomic_store_explicit(&frame_pending, 0, memory_order_relaxed);
        changed = true;
    }
    portEXIT_CRITICAL(&frame_lock);
    return changed;
}

/**
 * @brief GPTimer 中断 on_alarm,定时器每 40 μs 触发中断：
 * 
 * @param timer 
 * @param event 
 * @param arg 
 * @return true 
 * @return false 
 */
static bool IRAM_ATTR on_alarm(gptimer_handle_t timer,const gptimer_alarm_event_data_t *event, void *arg)
{
    (void)timer;
    (void)event;
    // 只记时间并唤醒任务，SPI 和 PSRAM 工作均在任务中执行。
    //记录时间戳、递增 `alarm_sequence`
    last_alarm_us = (uint32_t)esp_timer_get_time();

    ++alarm_sequence;

    //`vTaskNotifyGiveFromISR` 给输出任务发通知唤醒
    BaseType_t wake = pdFALSE;

    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &wake);

    return wake == pdTRUE;
}
/**
 * @brief 钩子函数
 * 
 * @return true 
 * @return false 
 */
static bool idle1_hook(void)
{
    ++idle1_sequence;
    return true;
}

/**
 * @brief 创建并启动 ESP-IDF 的 GPTimer，作为打点节拍源
 * 
 * @return esp_err_t 
 */
static esp_err_t start_timer(void)
{
    gptimer_handle_t timer;
    const gptimer_config_t config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,          //向上计数
        .resolution_hz = 1000000,               //resolution_hz = 1000000：定时器计数频率 1 MHz → 1 个 tick = 1 μs；
    };
    esp_err_t err = gptimer_new_timer(&config, &timer);
    if (err != ESP_OK) {
        return err;
    }
    const gptimer_event_callbacks_t callbacks = { .on_alarm = on_alarm };
    //注册回调 on_alarm，并且把当前任务句柄（output_task）作为回调参数传给 ISR；ISR 里面用这个句柄发任务通知唤醒
    err = gptimer_register_event_callbacks(timer, &callbacks, xTaskGetCurrentTaskHandle());
    if (err == ESP_OK) {
        const gptimer_alarm_config_t alarm = {
            .alarm_count = PERIOD_US,           //`PERIOD_US = 40`：计数到 40 就触发 alarm；自动重装，持续周期性触发，也就是 40 μs 一次节拍
            .reload_count = 0,
            .flags.auto_reload_on_alarm = true,
        };
        err = gptimer_set_alarm_action(timer, &alarm);
    }
    if (err == ESP_OK) {
        err = gptimer_enable(timer);
        if (err == ESP_OK) {
            err = gptimer_start(timer);
            if (err != ESP_OK) {
                gptimer_disable(timer);
            }
        }
    }
    if (err != ESP_OK) {
        gptimer_del_timer(timer);
    }
    return err;
}

/**
 * @brief 直方图打桩函数
 * 
 * @param bins 
 * @param size 
 * @param sample 
 */
static void increment_bin(uint32_t *bins, size_t size, uint32_t sample)
{
    ++bins[sample < size ? sample : size - 1];
}

/**
 * @brief percentile 分位数计算
 * 
 * @param bins 
 * @param size 
 * @param pct 
 * @return unsigned 
 */
static unsigned percentile(const uint32_t *bins, size_t size, unsigned pct)
{
    uint32_t total = 0;
    for (size_t i = 0; i < size; ++i) {
        total += bins[i];
    }
    if (total == 0) {
        return 0;
    }
    const uint32_t rank = (total * pct + 99) / 100;
    uint32_t seen = 0;
    for (size_t i = 0; i < size; ++i) {
        seen += bins[i];
        if (seen >= rank) {
            return i;
        }
    }
    return size - 1;
}

/**
 * @brief 打印统计日志
 * 
 * @param arg 
 */
static void protect_laser(output_stats_t *stats, protection_reason_t reason)
{
    if (laser_ctrl_set_ready(false)) {
        ++stats->disarmed;
    }
    ++stats->protections[reason];
    stats->last_protection = reason;
}

static void set_track_light(output_stats_t *stats, bool light)
{
    const uint32_t start = time_us();
    laser_ctrl_set_track_light(light);
    const uint32_t elapsed = time_us() - start;
    if (elapsed > stats->max_gate_us) {
        stats->max_gate_us = elapsed;
    }
}

static void report_task(void *arg)
{
    (void)arg;
    uint32_t last_bytes = 0, last_frames = 0, last_replaced = 0;
    uint32_t last_pwm_starts = 0, last_open_accepted = 0, last_open_rejected = 0;
    for (;;) {
        output_stats_t *stats;
        xQueueReceive(stats_ready, &stats, portMAX_DELAY);
        const uint32_t bytes = atomic_load_explicit(&received_bytes, memory_order_relaxed);
        const uint32_t frames = atomic_load_explicit(&published_frames, memory_order_relaxed);
        const uint32_t replaced = atomic_load_explicit(&replaced_frames, memory_order_relaxed);
        const uint32_t rx_per_sec = (uint64_t)(bytes - last_bytes) * 1000000 / stats->window_us;
        ESP_LOGI(TAG, "RX=%" PRIu32 " B/s frames=%" PRIu32 " replaced=%" PRIu32
                 " writes=%" PRIu32 " held=%" PRIu32
                 " missed=%" PRIu32 " max_burst=%" PRIu32
                 " deadline=%" PRIu32 " spi_errors=%" PRIu32
                 " recoveries=%" PRIu32 " idle_yields=%" PRIu32,
                 rx_per_sec, frames - last_frames, replaced - last_replaced,
                 stats->writes, stats->held, stats->missed, stats->max_missed_burst,
                 stats->deadline, stats->spi_errors, stats->recoveries, stats->idle_yields);
        ESP_LOGI(TAG, "period max=%" PRIu32 " us, |period-40| P99=%u us,"
                 " alarm-to-submit max=%" PRIu32 " us,"
                 " RX-to-submit P50/P99/max=%u/%u/%" PRIu32 " us",
                 stats->max_period_us, percentile(stats->jitter, JITTER_BINS, 99),
                 stats->max_completion_us, percentile(stats->latency, LATENCY_BINS, 50),
                 percentile(stats->latency, LATENCY_BINS, 99), stats->max_latency_us);
        const laser_ctrl_status_t laser = laser_ctrl_get_status();
        ESP_LOGI(TAG, "laser mode=%s points=%u enabled=%u ready=%u track_light=%u level=%u"
                 " pwm_starts=%" PRIu32 " gate_max=%" PRIu32 " us"
                 " open_ok=%" PRIu32 " open_rejected=%" PRIu32,
                 stats->marked ? "marked" : "legacy", (unsigned)stats->point_count,
                 (unsigned)laser.enabled, (unsigned)laser.ready, (unsigned)laser.track_light,
                 (unsigned)laser.brightness, laser.pwm_starts - last_pwm_starts, stats->max_gate_us,
                 laser.open_accepted - last_open_accepted, laser.open_rejected - last_open_rejected);
        ESP_LOGI(TAG, "laser protection missed=%" PRIu32 " deadline=%" PRIu32
                 " spi=%" PRIu32 " overload=%" PRIu32 " idle=%" PRIu32
                 " disarmed=%" PRIu32 " last=%s",
                 stats->protections[PROTECT_MISSED], stats->protections[PROTECT_DEADLINE],
                 stats->protections[PROTECT_SPI], stats->protections[PROTECT_OVERLOAD],
                 stats->protections[PROTECT_IDLE], stats->disarmed,
                 protection_names[stats->last_protection]);
        if (stats->marked) {
            ESP_LOGI(TAG, "timing max_us wake=%" PRIu32 " prepare=%" PRIu32
                     " dac=%" PRIu32 " post=%" PRIu32 " late_refills=%" PRIu32
                     " late_before_dac=%" PRIu32 " late_at_dac=%" PRIu32
                     " late_after_dac=%" PRIu32,
                     stats->max_wake_us, stats->max_prepare_us, stats->max_dac_us,
                     stats->max_post_us, stats->late_refills, stats->late_before_dac,
                     stats->late_at_dac, stats->late_after_dac);
        }
        last_pwm_starts = laser.pwm_starts;
        last_open_accepted = laser.open_accepted;
        last_open_rejected = laser.open_rejected;
        last_bytes = bytes;
        last_frames = frames;
        last_replaced = replaced;
        // 统计缓冲由报告任务清零，输出任务只交换指针。
        memset(stats, 0, sizeof(*stats));
        xQueueSend(stats_free, &stats, 0);
    }
}

/**
 * @brief 核心实时播放任务
 * 
 * @param arg 
 */
static void IRAM_ATTR output_task(void *arg)
{
    (void)arg;
    int actual_khz = 0;
    //初始化 DAC
    esp_err_t err = dac8562_init(&actual_khz);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "DAC initialized at center; SCLK=%d kHz", actual_khz);
        //注册 idle 钩子：用来检测 CPU 是不是一直忙、进不了 idle；
        err = esp_register_freertos_idle_hook_for_cpu(idle1_hook, xPortGetCoreID());
        if (err == ESP_OK) {
            //启动节拍定时器
            err = start_timer();
            if (err != ESP_OK) {
                esp_deregister_freertos_idle_hook_for_cpu(idle1_hook, xPortGetCoreID());
            }
        }
        if (err != ESP_OK) {
            dac8562_release_bus();
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DAC output unavailable: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    //初始状态标记激光就绪
    atomic_store(&last_xy, ((uint32_t)DAC8562_CENTER_CODE << 16) | DAC8562_CENTER_CODE);
    laser_ctrl_set_ready(true);

    bool healthy = true;

    track_frame_t frame = {0};
    galvo_point_t last_point = { .x = DAC8562_CENTER_CODE, .y = DAC8562_CENTER_CODE };
    bool track_light = true;
    bool open_after_wait = false;
    uint32_t wait_started = 0, wait_us = 0;
    bool last_point_valid = true;
    uint16_t point_index = 0, cache_start = 0, cached = 0;
    bool first_point = false;
    uint32_t previous_alarm = 0, previous_submit = 0, seen_alarm = 0;
    uint32_t overload_start = time_us(), late_in_window = 0;
    bool have_alarm = false, have_submit = false;
    uint32_t window_start = time_us();
    uint32_t last_idle_us = window_start;
    uint32_t seen_idle = idle1_sequence;
    output_stats_t *stats = &stats_storage[0];

   
    for (;;) {
         //阻塞等待定时器中断唤醒
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // 通知只负责唤醒。定时器与任务在同一核，锁内取一致的序号和时间。
        // 若中断恰在唤醒和取样之间到达，下次唤醒会跳过重复序号。
        //临界区一次性读出节拍序号和时间，保证两者配对一致
        portENTER_CRITICAL(&tick_lock);
        const uint32_t current_alarm = alarm_sequence;
        const uint32_t alarm = last_alarm_us;
        portEXIT_CRITICAL(&tick_lock);
        //ticks 代表从上次处理到现在一共来了多少个节拍。ticks > 1代表漏拍（missed），定时器中断来了但是任务来不及处理。
        const uint32_t ticks = current_alarm - seen_alarm;
        if (ticks == 0) {
            continue;
        }
        const uint32_t awake = time_us();
        seen_alarm = current_alarm;

        uint32_t missed = ticks - 1;
        if (have_alarm) {
            // 中断屏蔽可能合并硬件事件；用长间隔补记这一类漏拍。
            const uint32_t slots_elapsed = (alarm - previous_alarm + PERIOD_US / 2) / PERIOD_US;
            if (slots_elapsed > ticks) {
                missed = slots_elapsed - 1;
            }
        }
        stats->missed += missed;
        if (missed > stats->max_missed_burst) {
            stats->max_missed_burst = missed;
        }
        previous_alarm = alarm;
        have_alarm = true;

        const bool was_scanning = frame.count > 1;
        const galvo_timing_t previous_timing = frame.timing;

        //如果拿到新帧，重置点索引、缓存标记，标记这是本帧第一个点（用来算端到端延迟）
        if (take_pending(&frame)) {
            if (was_scanning != (frame.count > 1)) {
                have_submit = false;
            }
            point_index = 0;
            cached = 0;
            first_point = frame.count != 0;
            if (frame.count == 0) {
                // 内部停止帧取消所有待执行的出光和移动，保持最后一次成功提交的位置。
                open_after_wait = false;
                wait_us = 0;
                have_submit = false;
                set_track_light(stats, true);
                track_light = true;
            } else if (previous_timing.marked || frame.timing.marked || !track_light) {
                // 等待必须从实际关光之后算。切回旧帧时沿用离开的新帧延时。
                if (!frame.timing.marked) {
                    frame.timing.on_ticks = previous_timing.on_ticks;
                    frame.timing.off_ticks = previous_timing.off_ticks;
                }
                if (track_light) {
                    set_track_light(stats, false);
                }
                track_light = false;
                open_after_wait = false;
                wait_started = time_us();
                wait_us = frame.timing.off_ticks * PERIOD_US;
            }
        }

        const bool synchronized = previous_timing.marked || frame.timing.marked;
        if (missed && synchronized && healthy) {
            protect_laser(stats, PROTECT_MISSED);
            healthy = false;
        }

        const bool waiting = wait_us != 0 && time_us() - wait_started < wait_us;
        const bool timing_hold = waiting || open_after_wait;
        if (!waiting && open_after_wait) {
            // 开光拍只切换门控，下一拍才移动，留足起始点的正常停留时间。
            open_after_wait = false;
            wait_us = 0;
            set_track_light(stats, true);
            track_light = true;
        } else if (!waiting) {
            wait_us = 0;
        }

        galvo_point_t point = last_point;

        bool refilled = false;
        if (!timing_hold && frame.count > 0) {
            if (frame.timing.marked) {
                // 逐点读取，让硬件 cache 随扫描推进，避免单拍承担整批 PSRAM 拷贝。
                point = frame.points[point_index];
            } else {
                if (cached == 0 || point_index < cache_start ||
                    point_index >= cache_start + cached) {
                    cache_start = point_index;
                    const uint16_t available = frame.count - point_index;
                    cached = available < CACHE_POINTS ? available : CACHE_POINTS;
                    memcpy(point_cache, frame.points + cache_start, cached * sizeof(point));
                    refilled = true;
                }
                point = point_cache[point_index - cache_start];
            }
        }
        // DAC 保持已锁存的电压，回中和单点停留不必反复发送同一组 SPI 帧。
        // 多点扫描仍逐拍发送，即使相邻点相同也保留原有的停留时序。
        //如果是多点扫描（`count>1`）：哪怕坐标不变，也要发 DAC，保证时序、停留时间严格符合节拍
        //如果是单点、并且坐标没变、上一次有效：不写 SPI，标记为 `held`，节省 SPI 带宽；
        //如果上次 DAC 出错无效，强制重写。
        const bool write_dac = !timing_hold && (frame.count > 1 || !last_point_valid ||
            point.x != last_point.x || point.y != last_point.y);
        //输出 + 健康判断
        const uint32_t before_dac = synchronized && write_dac ? time_us() : awake;
        err = write_dac ? dac8562_write_xy(point.x, point.y) : ESP_OK;
        const uint32_t submit = time_us();
        uint32_t done = submit;
        if (err == ESP_OK && !timing_hold) {
            // 标记只决定从当前点出发的线段。末点和单点始终关光。
            const bool want_light = !frame.timing.marked ||
                (point_index + 1 < frame.count && (point.flags & GALVO_POINT_LIGHT));
            if (want_light != track_light) {
                if (want_light && frame.timing.on_ticks != 0) {
                    open_after_wait = true;
                    wait_started = submit;
                    wait_us = frame.timing.on_ticks * PERIOD_US;
                } else {
                    set_track_light(stats, want_light);
                    track_light = want_light;
                    done = time_us();
                    if (!want_light) {
                        wait_started = done;
                        wait_us = frame.timing.off_ticks * PERIOD_US;
                    }
                }
            }
        }
        const uint32_t completion = done - alarm;
        if (synchronized) {
            const uint32_t wake_us = awake - alarm;
            const uint32_t prepare_us = (write_dac ? before_dac : submit) - awake;
            const uint32_t dac_us = write_dac ? submit - before_dac : 0;
            const uint32_t post_us = done - submit;
            if (wake_us > stats->max_wake_us) stats->max_wake_us = wake_us;
            if (prepare_us > stats->max_prepare_us) stats->max_prepare_us = prepare_us;
            if (dac_us > stats->max_dac_us) stats->max_dac_us = dac_us;
            if (post_us > stats->max_post_us) stats->max_post_us = post_us;
            if (err == ESP_OK && completion >= PERIOD_US) {
                if (refilled) ++stats->late_refills;
                if (wake_us + prepare_us >= PERIOD_US) {
                    ++stats->late_before_dac;
                } else if (submit - alarm >= PERIOD_US) {
                    ++stats->late_at_dac;
                } else {
                    ++stats->late_after_dac;
                }
            }
        }
        if (err == ESP_OK && synchronized && completion >= PERIOD_US && healthy) {
            protect_laser(stats, PROTECT_DEADLINE);
            healthy = false;
        }
        if (err != ESP_OK) {
            //SPI 出错：标记 `last_point_valid = false`，统计 `spi_errors`；如果之前是健康状态，立刻 `laser_ctrl_set_ready(false)`，触发激光关断保护；
            last_point_valid = false;
            ++stats->spi_errors;
            if (healthy) {
                protect_laser(stats, PROTECT_SPI);
                healthy = false;
            }
        } else {
            //恢复正常并且没有漏拍、周期满足：恢复 `laser_ctrl_set_ready(true)`，激光允许开启
            if (!healthy && !timing_hold && missed == 0 && completion < PERIOD_US) {
                laser_ctrl_set_ready(true);
                healthy = true;
            }
            if (write_dac) {
                last_point = point;
                atomic_store_explicit(&last_xy, ((uint32_t)point.x << 16) | point.y, memory_order_relaxed);
                last_point_valid = true;
                ++stats->writes;
            } else {
                ++stats->held;
            }
            if (completion > stats->max_completion_us) {
                stats->max_completion_us = completion;
            }
            if (completion >= PERIOD_US) {
                ++stats->deadline;
            }
            if (write_dac && frame.count > 1 && have_submit) {
                const uint32_t period = submit - previous_submit;
                const uint32_t deviation = period >= PERIOD_US
                    ? period - PERIOD_US : PERIOD_US - period;
                increment_bin(stats->jitter, JITTER_BINS, deviation);
                if (period > stats->max_period_us) {
                    stats->max_period_us = period;
                }
            }
            have_submit = write_dac && frame.count > 1;
            if (have_submit) {
                previous_submit = submit;
            }
            if (!timing_hold && first_point) {
                const uint32_t latency = submit - frame.received_us;
                increment_bin(stats->latency, LATENCY_BINS, latency);
                if (latency > stats->max_latency_us) {
                    stats->max_latency_us = latency;
                }
                first_point = false;
            }
            if (!timing_hold && frame.count > 0 && ++point_index == frame.count) {
                point_index = 0;
            }
        }

        if (submit - overload_start >= OVERLOAD_WINDOW_US) {
            overload_start = submit;
            late_in_window = 0;
        }
        if (missed > 0 || completion >= PERIOD_US || err != ESP_OK) {
            ++late_in_window;
        }
        const uint32_t idle = idle1_sequence;
        if (seen_idle != idle) {
            seen_idle = idle;
            last_idle_us = submit;
        }
        const bool idle_starved = submit - last_idle_us >= MAX_IDLE_GAP_US;
        if (late_in_window >= MAX_LATE_IN_WINDOW || idle_starved) {
            // 持续过载时主动阻塞，避免高优先级任务一直就绪饿死 IDLE1。
            // 此分支只处理异常，正常输出没有额外延时。看门狗继续启用。
            ++stats->recoveries;
            if (idle_starved) {
                ++stats->idle_yields;
            }
            late_in_window = 0;
            overload_start = submit;
            if (healthy) {
                protect_laser(stats, idle_starved ? PROTECT_IDLE : PROTECT_OVERLOAD);
                healthy = false;
            }
            //主动让出 CPU，给 idle 任务跑，防止看门狗或者系统彻底锁死；
            vTaskDelay(2);
            last_idle_us = time_us();
        }

        if (submit - window_start >= REPORT_US) {
            output_stats_t *next;
            if (xQueueReceive(stats_free, &next, 0) == pdPASS) {
                stats->window_us = submit - window_start;
                stats->marked = frame.timing.marked;
                stats->point_count = frame.count;
                next->last_protection = stats->last_protection;
                window_start = submit;
                xQueueSend(stats_ready, &stats, 0);
                stats = next;
            }
        }
    }
}

/**
 * @brief 引擎初始化
 * 
 * @return esp_err_t 
 */
esp_err_t playback_start(void)
{
    //三块帧缓冲区放在 SPIRAM，每块最大容纳 `GALVO_MAX_POINTS` 个点。
    for (int i = 0; i < FRAME_SLOTS; ++i) {
        slots[i].points = heap_caps_malloc(GALVO_MAX_POINTS * sizeof(galvo_point_t),MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!slots[i].points) {
            for (int j = 0; j < i; ++j) {
                heap_caps_free(slots[j].points);
            }
            return ESP_ERR_NO_MEM;
        }
    }
    stats_ready = xQueueCreate(1, sizeof(output_stats_t *));
    stats_free = xQueueCreate(1, sizeof(output_stats_t *));
    if (!stats_ready || !stats_free) {
        return ESP_ERR_NO_MEM;
    }
    output_stats_t *free_stats = &stats_storage[1];
    xQueueSend(stats_free, &free_stats, 0);
    if (xTaskCreatePinnedToCore(report_task, "galvo_stats", 4096, NULL, 2,NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(output_task, "galvo_dac", 4096, NULL, 20,NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
