#pragma once

#include <stddef.h>
#include <stdint.h>

#define GALVO_MAX_POINTS 25000

enum { FRAME_LASER_ON = UINT16_MAX - 1, FRAME_LASER_OFF = UINT16_MAX };

typedef struct {
    uint16_t x;
    uint16_t y;
} galvo_point_t;

typedef struct {
    galvo_point_t *points;
    uint16_t count;
    uint16_t index;
    uint8_t state;
    uint8_t data_bytes;
    uint8_t xy[4];
    uint8_t laser_opcode;
} frame_parser_t;

void frame_parser_reset(frame_parser_t *parser, galvo_point_t *points);
// 返回 0 表示没有完整消息，1～GALVO_MAX_POINTS 表示坐标点数，另有两个激光事件。
// 仅坐标帧需要发布并切换可写缓冲。
uint16_t frame_parser_byte(frame_parser_t *parser, uint8_t byte);
