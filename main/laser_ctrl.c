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
static uint8_t brightness = 255;

// 所有调用者均在任务上下文，互斥锁串行化跨核 PWM 操作。
static void apply_output(void)
{
    if (!enabled || !output_ready || brightness == 0) {
        ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0));
    } else {
        // 8 位计数周期为 256；最大占空比映射到 256，实现持续高电平。
        const uint32_t duty = ((uint32_t)brightness * 256 + 127) / 255;
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
    }
}

void laser_ctrl_set_ready(bool ready)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    output_ready = ready;
    if (!ready) {
        enabled = false;
        apply_output();
    }
    xSemaphoreGive(state_lock);
}

void laser_ctrl_apply_command(bool enable)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    if (!enable || output_ready) {
        enabled = enable;
        apply_output();
    }
    xSemaphoreGive(state_lock);
}

void laser_ctrl_set_brightness(uint8_t level)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    brightness = level;
    apply_output();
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
