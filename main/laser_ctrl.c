#include "laser_ctrl.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"

#define LASER_OUTPUT GPIO_NUM_3

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static bool output_ready;

void laser_ctrl_set_ready(bool ready)
{
    portENTER_CRITICAL(&state_lock);
    output_ready = ready;
    if (!ready) {
        gpio_set_level(LASER_OUTPUT, 0);
    }
    portEXIT_CRITICAL(&state_lock);
}

void laser_ctrl_apply_command(bool enable)
{
    // 串口开关与 DAC 故障关断共用一把锁。故障期间的开命令不会排队。
    portENTER_CRITICAL(&state_lock);
    if (!enable || output_ready) {
        gpio_set_level(LASER_OUTPUT, enable ? 1 : 0);
    }
    portEXIT_CRITICAL(&state_lock);
}

esp_err_t laser_ctrl_init(void)
{
    // 上电先清输出锁存，再使能输出引脚，避免初始化时点亮。
    gpio_set_level(LASER_OUTPUT, 0);
    const gpio_config_t output = {
        .pin_bit_mask = 1ULL << LASER_OUTPUT,
        .mode = GPIO_MODE_OUTPUT,
    };
    return gpio_config(&output);
}
