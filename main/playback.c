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
#include "freertos/queue.h"
#include "freertos/task.h"

enum {
    FRAME_SLOTS = 3,
    CACHE_POINTS = 32,
    PERIOD_US = 40,
    REPORT_US = 5000000,
    JITTER_BINS = 256,
    LATENCY_BINS = 1024,
};

typedef struct {
    galvo_point_t *points;
    uint16_t count;
    uint32_t received_us;
} track_frame_t;

typedef struct {
    uint32_t jitter[JITTER_BINS];
    uint32_t latency[LATENCY_BINS];
    uint32_t writes;
    uint32_t missed;
    uint32_t max_missed_burst;
    uint32_t deadline;
    uint32_t spi_errors;
    uint32_t max_period_us;
    uint32_t max_completion_us;
    uint32_t max_latency_us;
    uint32_t window_us;
} output_stats_t;

static const char *TAG = "playback";
static track_frame_t slots[FRAME_SLOTS];
static portMUX_TYPE frame_lock = portMUX_INITIALIZER_UNLOCKED;
static int filling = 0;
static int pending = -1;
static int playing = -1;
static atomic_uint received_bytes, published_frames, replaced_frames;
static QueueHandle_t stats_ready, stats_free;
static output_stats_t stats_storage[2];
static portMUX_TYPE tick_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t last_alarm_us;
static galvo_point_t point_cache[CACHE_POINTS];

static uint32_t time_us(void)
{
    return (uint32_t)esp_timer_get_time();
}

galvo_point_t *playback_write_buffer(void)
{
    return slots[filling].points;
}

galvo_point_t *playback_publish(uint16_t count, uint32_t received_us)
{
    // USB 任务只写 filling。锁内转移所有权，DAC 正在读取的 playing 不会被回收。
    slots[filling].count = count;
    slots[filling].received_us = received_us;
    portENTER_CRITICAL(&frame_lock);
    const bool replaced = pending >= 0;
    const int old_pending = pending;
    pending = filling;
    if (replaced) {
        filling = old_pending;
    } else {
        for (int i = 0; i < FRAME_SLOTS; ++i) {
            if (i != playing && i != pending) {
                filling = i;
                break;
            }
        }
    }
    portEXIT_CRITICAL(&frame_lock);
    atomic_fetch_add_explicit(&published_frames, 1, memory_order_relaxed);
    if (replaced) {
        atomic_fetch_add_explicit(&replaced_frames, 1, memory_order_relaxed);
    }
    return slots[filling].points;
}

void playback_record_rx(size_t bytes)
{
    atomic_fetch_add_explicit(&received_bytes, bytes, memory_order_relaxed);
}

static bool take_pending(track_frame_t *frame)
{
    bool changed = false;
    portENTER_CRITICAL(&frame_lock);
    if (pending >= 0) {
        playing = pending;
        pending = -1;
        *frame = slots[playing];
        changed = true;
    }
    portEXIT_CRITICAL(&frame_lock);
    return changed;
}

static bool IRAM_ATTR on_alarm(gptimer_handle_t timer,
                               const gptimer_alarm_event_data_t *event, void *arg)
{
    (void)timer;
    (void)event;
    // 只记时间并唤醒任务，SPI 和 PSRAM 工作均在任务中执行。
    last_alarm_us = (uint32_t)esp_timer_get_time();
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &wake);
    return wake == pdTRUE;
}

static esp_err_t start_timer(void)
{
    gptimer_handle_t timer;
    const gptimer_config_t config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    esp_err_t err = gptimer_new_timer(&config, &timer);
    if (err != ESP_OK) {
        return err;
    }
    const gptimer_event_callbacks_t callbacks = { .on_alarm = on_alarm };
    err = gptimer_register_event_callbacks(timer, &callbacks, xTaskGetCurrentTaskHandle());
    if (err == ESP_OK) {
        const gptimer_alarm_config_t alarm = {
            .alarm_count = PERIOD_US,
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

static void increment_bin(uint32_t *bins, size_t size, uint32_t sample)
{
    ++bins[sample < size ? sample : size - 1];
}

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

static void report_task(void *arg)
{
    (void)arg;
    uint32_t last_bytes = 0, last_frames = 0, last_replaced = 0;
    for (;;) {
        output_stats_t *stats;
        xQueueReceive(stats_ready, &stats, portMAX_DELAY);
        const uint32_t bytes = atomic_load_explicit(&received_bytes, memory_order_relaxed);
        const uint32_t frames = atomic_load_explicit(&published_frames, memory_order_relaxed);
        const uint32_t replaced = atomic_load_explicit(&replaced_frames, memory_order_relaxed);
        const uint32_t rx_per_sec = (uint64_t)(bytes - last_bytes) * 1000000 / stats->window_us;
        ESP_LOGI(TAG, "RX=%" PRIu32 " B/s frames=%" PRIu32 " replaced=%" PRIu32
                 " writes=%" PRIu32 " missed=%" PRIu32 " max_burst=%" PRIu32
                 " deadline=%" PRIu32 " spi_errors=%" PRIu32,
                 rx_per_sec, frames - last_frames, replaced - last_replaced,
                 stats->writes, stats->missed, stats->max_missed_burst,
                 stats->deadline, stats->spi_errors);
        ESP_LOGI(TAG, "period max=%" PRIu32 " us, |period-40| P99=%u us,"
                 " alarm-to-submit max=%" PRIu32 " us,"
                 " RX-to-submit P50/P99/max=%u/%u/%" PRIu32 " us",
                 stats->max_period_us, percentile(stats->jitter, JITTER_BINS, 99),
                 stats->max_completion_us, percentile(stats->latency, LATENCY_BINS, 50),
                 percentile(stats->latency, LATENCY_BINS, 99), stats->max_latency_us);
        last_bytes = bytes;
        last_frames = frames;
        last_replaced = replaced;
        // 统计缓冲由报告任务清零，输出任务只交换指针。
        memset(stats, 0, sizeof(*stats));
        xQueueSend(stats_free, &stats, 0);
    }
}

static void output_task(void *arg)
{
    (void)arg;
    int actual_khz = 0;
    esp_err_t err = dac8562_init(&actual_khz);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "DAC initialized at center; SCLK=%d kHz", actual_khz);
        err = start_timer();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DAC output unavailable: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    laser_ctrl_set_ready(true);
    bool healthy = true;

    track_frame_t frame = {0};
    uint16_t point_index = 0, cache_start = 0, cached = 0;
    bool first_point = false;
    uint32_t previous_alarm = 0, previous_submit = 0;
    bool have_alarm = false, have_submit = false;
    uint32_t window_start = time_us();
    output_stats_t *stats = &stats_storage[0];

    for (;;) {
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
        // 定时器中断在同一核，关中断后一起取剩余计数和最新时刻。
        portENTER_CRITICAL(&tick_lock);
        const uint32_t ticks = 1 + ulTaskNotifyTake(pdTRUE, 0);
        const uint32_t alarm = last_alarm_us;
        portEXIT_CRITICAL(&tick_lock);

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

        if (take_pending(&frame)) {
            point_index = 0;
            cached = 0;
            first_point = true;
        }

        galvo_point_t point = { DAC8562_CENTER_CODE, DAC8562_CENTER_CODE };
        if (frame.count > 0) {
            if (cached == 0 || point_index < cache_start ||
                point_index >= cache_start + cached) {
                cache_start = point_index;
                const uint16_t available = frame.count - point_index;
                cached = available < CACHE_POINTS ? available : CACHE_POINTS;
                memcpy(point_cache, frame.points + cache_start, cached * sizeof(point));
            }
            point = point_cache[point_index - cache_start];
        }
        err = dac8562_write_xy(point.x, point.y);
        const uint32_t submit = time_us();
        if (err != ESP_OK) {
            ++stats->spi_errors;
            if (healthy) {
                laser_ctrl_set_ready(false);
                healthy = false;
            }
        } else {
            if (!healthy) {
                laser_ctrl_set_ready(true);
                healthy = true;
            }
            ++stats->writes;
            const uint32_t completion = submit - alarm;
            if (completion > stats->max_completion_us) {
                stats->max_completion_us = completion;
            }
            if (completion >= PERIOD_US) {
                ++stats->deadline;
            }
            if (have_submit) {
                const uint32_t period = submit - previous_submit;
                const uint32_t deviation = period >= PERIOD_US
                    ? period - PERIOD_US : PERIOD_US - period;
                increment_bin(stats->jitter, JITTER_BINS, deviation);
                if (period > stats->max_period_us) {
                    stats->max_period_us = period;
                }
            }
            previous_submit = submit;
            have_submit = true;
            if (first_point) {
                const uint32_t latency = submit - frame.received_us;
                increment_bin(stats->latency, LATENCY_BINS, latency);
                if (latency > stats->max_latency_us) {
                    stats->max_latency_us = latency;
                }
                first_point = false;
            }
            if (frame.count > 0 && ++point_index == frame.count) {
                point_index = 0;
            }
        }

        if (submit - window_start >= REPORT_US) {
            output_stats_t *next;
            if (xQueueReceive(stats_free, &next, 0) == pdPASS) {
                stats->window_us = submit - window_start;
                window_start = submit;
                xQueueSend(stats_ready, &stats, 0);
                stats = next;
            }
        }
    }
}

esp_err_t playback_start(void)
{
    for (int i = 0; i < FRAME_SLOTS; ++i) {
        slots[i].points = heap_caps_malloc(GALVO_MAX_POINTS * sizeof(galvo_point_t),
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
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
    if (xTaskCreatePinnedToCore(report_task, "galvo_stats", 4096, NULL, 2,
                                NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(output_task, "galvo_dac", 4096, NULL, 20,
                                NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
