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
#include "freertos/FreeRTOS.h"

//激光器驱动IO引脚定义
#define LASER_OUTPUT GPIO_NUM_3

//创建自旋锁，初始化成未上锁状态
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
//全局状态标记
static bool output_ready;

/**
 * @brief 设置激光模块就绪状态，实现故障联锁保护
 * @param ready  true：模块就绪；false：故障，立即关断激光
 * @note 故障恢复为就绪后，不会自动开启激光，需要调用使能接口主动打开
 */
void laser_ctrl_set_ready(bool ready)
{
    portENTER_CRITICAL(&state_lock);
    output_ready = ready;
    if (!ready) {
        gpio_set_level(LASER_OUTPUT, 0);
    }
    portEXIT_CRITICAL(&state_lock);
}

/**
 * @brief 控制激光器开关函数
 * 
 * @param enable true：打开激光；false，关断激光
 * @note USB CDC 的完整激光命令调用。关命令始终有效。
 */
void laser_ctrl_apply_command(bool enable)
{
    // 串口开关与 DAC 故障关断共用一把锁。故障期间的开命令不会排队。
    portENTER_CRITICAL(&state_lock);
    if (!enable || output_ready) {
        gpio_set_level(LASER_OUTPUT, enable ? 1 : 0);
    }
    portEXIT_CRITICAL(&state_lock);
}
/**
 * @brief 初始化激光器
 * 
 * @return esp_err_t 
 */
esp_err_t laser_ctrl_init(void)
{
    // 上电先清输出锁存，再使能输出引脚，避免初始化时点亮。
    //高电平亮，低电平灭
    gpio_set_level(LASER_OUTPUT, 0);

    const gpio_config_t output = {
        .pin_bit_mask = 1ULL << LASER_OUTPUT,//1ULL << LASER_OUTPUT`：把对应引脚位置置 1，表示要配置这个 GPIO；
        .mode = GPIO_MODE_OUTPUT,//普通推挽输出
    };
    return gpio_config(&output);
}
