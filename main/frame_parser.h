/**
 * @file frame_parser.h
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-06
 * @note 帧解析
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GALVO_MAX_POINTS 25000//帧坐标帧最多允许 25000 个振镜点。


//`UINT16_MAX` 就是 `0xFFFF`。- `FRAME_LASER_ON = 0xFFFE` `FRAME_LASER_OFF = 0xFFFF`
enum { FRAME_CONTROL = UINT16_MAX - 3, FRAME_LASER_BRIGHTNESS = UINT16_MAX - 2, FRAME_LASER_ON = UINT16_MAX - 1, FRAME_LASER_OFF = UINT16_MAX };

enum { GALVO_MARKED_FRAME = 0xfffe, GALVO_POINT_LIGHT = 1 };

typedef struct {
    bool marked;
    uint8_t on_ticks;
    uint8_t off_ticks;
} galvo_timing_t;

enum { CONTROL_TYPE = 0xfd01, CONTROL_DATA_SIZE = 16 };
typedef struct {
    uint8_t opcode;
    uint8_t seq;
    uint8_t data[CONTROL_DATA_SIZE];
} control_request_t;

uint16_t frame_crc(const uint8_t *data, size_t size);

//振镜点结构体
typedef struct {
    uint16_t x;
    uint16_t y;
    uint8_t flags;
} galvo_point_t;

//解析器状态结构体
typedef struct {
    galvo_point_t *points;      // 外部传入：解析出来的点写到这块缓冲区
    uint16_t count;             // 当前帧声明的总点数
    uint16_t index;             // 已经解析完成的点下标
    uint8_t state;              // 状态机状态
    uint8_t data_bytes;         // 在 xy[4] 里已经收到多少字节
    uint8_t xy[4];              // 临时缓存：单个点 4 字节原始数据
    galvo_timing_t timing;
    control_request_t request;
    uint16_t crc;
    uint16_t received_crc;
    bool invalid_flags;
    uint8_t brightness;         // 已校验的亮度值 0～255
    uint8_t laser_opcode;       // 保存激光命令码（0xa5 / 0x5a），给校验用
} frame_parser_t;

/**
 * @brief 复合字面量初始化，把整个 `parser` 结构体覆盖重置
 * 
 * @param parser 
 * @param points 
 * @note  其余成员（`state`、`count`、`index`、`data_bytes`、`laser_opcode`、`xy[]`）会被零初始化； 解析器回到干净初始状态，准备接收下一帧。
 */
void frame_parser_reset(frame_parser_t *parser, galvo_point_t *points);

/**
 * @brief 一次喂入一个字节，状态机驱动
 * 
 * @param parser 
 * @param byte 
 * @return uint16_t 
 * @note// 返回 0 表示没有完整消息，1～GALVO_MAX_POINTS 表示坐标点数，另有三个激光事件和控制请求。仅坐标帧需要发布并切换可写缓冲。
 */
uint16_t frame_parser_byte(frame_parser_t *parser, uint8_t byte);
