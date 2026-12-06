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
void laser_ctrl_set_ready(bool ready);

/**
 * @brief 
 * 
 * @param enable 
 * 仅由应用 USB CDC 的完整激光命令调用。关命令始终有效。
 */
void laser_ctrl_apply_command(bool enable);

// 设置占空比，0～255；不会开启已关闭的激光。
void laser_ctrl_set_brightness(uint8_t level);
