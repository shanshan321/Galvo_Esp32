#pragma once

#include <stddef.h>
#include <stdint.h>

#define GALVO_MAX_POINTS 25000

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
} frame_parser_t;

void frame_parser_reset(frame_parser_t *parser, galvo_point_t *points);
// 返回 0 表示帧未完成。返回点数后，先发布完整帧，再给解析器换一块可写缓冲。
uint16_t frame_parser_byte(frame_parser_t *parser, uint8_t byte);
