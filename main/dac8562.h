/**
 * @file dac8562.h
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-06
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#define DAC8562_CENTER_CODE 0x8000
#define DAC8562_SPI_HZ 40000000

/**
 * @brief DAC初始化
 * 
 * @param actual_clock_khz 
 * @note 只能由 DAC 输出任务调用，初始化结束时完成两路回中。
 * @return esp_err_t 
 */
esp_err_t dac8562_init(int *actual_clock_khz);

/**
 * @brief DACxy双通道输出
 * 
 * @param x 
 * @param y 
 * @return esp_err_t 
 */
esp_err_t dac8562_write_xy(uint16_t x, uint16_t y);

/**
 * @brief 仅在输出任务初始化定时器失败时释放专用总线。
 * 
 */

void dac8562_release_bus(void);
