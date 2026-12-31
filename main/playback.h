/**
 * @file playback.h
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-06
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#pragma once

#include "esp_err.h"
#include "frame_parser.h"

// 初始化三块轨迹缓冲并创建输出任务。此后仅 USB 接收任务调用收帧接口。
esp_err_t playback_start(void);
galvo_point_t *playback_write_buffer(void);
galvo_point_t *playback_publish(uint16_t count, uint32_t received_us, galvo_timing_t timing);
void playback_record_rx(size_t bytes);
// 最近一次成功提交的 DAC 指令，X 在高 16 位。
uint32_t playback_last_xy(void);
