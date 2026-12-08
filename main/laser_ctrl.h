/**
 * @file laser_ctrl.h
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-05
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
/**
 * @brief 初始化激光器
 * 
 * @return esp_err_t 
 */
esp_err_t laser_ctrl_init(void);

/**
 * @brief 
 * 
 * @param ready 
 * DAC 输出故障时立即关断；恢复就绪不会自动打开激光。
 */
bool laser_ctrl_set_ready(bool ready); // 返回本次是否清除了全局开光许可。

/**
 * @brief 
 * 
 * @param enable 
 * 仅由应用 USB CDC 的完整激光命令调用。关命令始终有效。
 */
void laser_ctrl_apply_command(bool enable);

// 设置占空比，0～255；不会开启已关闭的激光。
void laser_ctrl_set_brightness(uint8_t level);

// 播放门控独立于全局许可，只由输出任务调用。
void laser_ctrl_set_track_light(bool light);

typedef struct {
    bool enabled;
    bool ready;
    bool track_light;
    uint8_t brightness;
    uint32_t pwm_starts;
    uint32_t open_accepted;
    uint32_t open_rejected;
} laser_ctrl_status_t;

// 日志任务读取状态，不参与激光控制的互斥锁。
laser_ctrl_status_t laser_ctrl_get_status(void);
