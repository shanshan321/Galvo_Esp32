/**
 * @file laser_ctrl.c
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-05
 * @note 激光器驱动
 * @copyright Copyright (c) 2026
 * 
 */

#include "laser_ctrl.h"

#include <stdatomic.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define LASER_OUTPUT GPIO_NUM_3
// 电源 PWM 试验频率；需根据实际激光模块的响应验证。
#define LASER_PWM_HZ 100000

static SemaphoreHandle_t state_lock;
static bool output_ready;
static bool enabled;
static bool track_light = true;
static uint8_t brightness = 255;
static uint32_t applied_duty;

// 将开关和亮度打包发布，日志任务不占用控制锁。
enum { STATUS_ENABLED = 1, STATUS_READY = 2, STATUS_TRACK_LIGHT = 4, STATUS_BRIGHTNESS_SHIFT = 8 };
static atomic_uint status_word = STATUS_TRACK_LIGHT | (255u << STATUS_BRIGHTNESS_SHIFT);
static atomic_uint pwm_starts, open_accepted, open_rejected;

static void publish_status(void)
{
    const unsigned word = (enabled ? STATUS_ENABLED : 0) |
        (output_ready ? STATUS_READY : 0) | (track_light ? STATUS_TRACK_LIGHT : 0) |
        ((unsigned)brightness << STATUS_BRIGHTNESS_SHIFT);
    atomic_store_explicit(&status_word, word, memory_order_relaxed);
}

laser_ctrl_status_t laser_ctrl_get_status(void)
{
    const unsigned word = atomic_load_explicit(&status_word, memory_order_relaxed);
    return (laser_ctrl_status_t) {
        .enabled = (word & STATUS_ENABLED) != 0,
        .ready = (word & STATUS_READY) != 0,
        .track_light = (word & STATUS_TRACK_LIGHT) != 0,
        .brightness = word >> STATUS_BRIGHTNESS_SHIFT,
        .pwm_starts = atomic_load_explicit(&pwm_starts, memory_order_relaxed),
        .open_accepted = atomic_load_explicit(&open_accepted, memory_order_relaxed),
        .open_rejected = atomic_load_explicit(&open_rejected, memory_order_relaxed),
    };
}

// 所有调用者均在任务上下文，互斥锁串行化跨核 PWM 操作。
static void apply_output(void)
{
    // 8 位计数周期为 256，255 映射到持续高电平。
    const uint32_t duty = enabled && output_ready && track_light
        ? ((uint32_t)brightness * 256 + 127) / 255 : 0;
    if (duty == applied_duty) {
        return;
    }
    if (duty == 0) {
        ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0));
    } else {
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
        if (applied_duty == 0) {
            atomic_fetch_add_explicit(&pwm_starts, 1, memory_order_relaxed);
        }
    }
    applied_duty = duty;
}

bool laser_ctrl_set_ready(bool ready)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    const bool disarmed = !ready && enabled;
    output_ready = ready;
    if (!ready) {
        enabled = false;
        apply_output();
    }
    publish_status();
    xSemaphoreGive(state_lock);
    return disarmed;
}

void laser_ctrl_apply_command(bool enable)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    if (enable) {
        atomic_uint *counter = output_ready ? &open_accepted : &open_rejected;
        atomic_fetch_add_explicit(counter, 1, memory_order_relaxed);
    }
    if (!enable || output_ready) {
        enabled = enable;
        apply_output();
        publish_status();
    }
    xSemaphoreGive(state_lock);
}

void laser_ctrl_set_brightness(uint8_t level)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    brightness = level;
    apply_output();
    publish_status();
    xSemaphoreGive(state_lock);
}

void laser_ctrl_set_track_light(bool light)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    if (track_light != light) {
        track_light = light;
        if (enabled && output_ready && brightness != 0) {
            apply_output();
        }
        publish_status();
    }
    xSemaphoreGive(state_lock);
}

esp_err_t laser_ctrl_init(void)
{
    gpio_set_level(LASER_OUTPUT, 0);
    const gpio_config_t output = {
        .pin_bit_mask = 1ULL << LASER_OUTPUT,
        .mode = GPIO_MODE_OUTPUT,
    };
    esp_err_t err = gpio_config(&output);
    if (err != ESP_OK) return err;
    state_lock = xSemaphoreCreateMutex();
    if (!state_lock) return ESP_ERR_NO_MEM;
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = LASER_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;
    const ledc_channel_config_t channel = {
        .gpio_num = LASER_OUTPUT,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    return ledc_channel_config(&channel);
}
