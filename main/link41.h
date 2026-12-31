#pragma once
#include <stdbool.h>
#include <stdint.h>

// 本机实测为紧凑帧，手册 V1.3 的长帧机型可编译时指定 LINK41_SIZE=32。
#ifndef LINK41_SIZE
#define LINK41_SIZE 19
#endif
#if LINK41_SIZE != 19 && LINK41_SIZE != 32
#error Unsupported LINK41 frame length
#endif
enum { LINK41_TIMEOUT_US = 100000 };

bool link41_window(uint8_t mode, uint16_t x, uint16_t y, uint8_t packet[10]);

typedef struct {
    uint8_t mode, command, result;
    uint16_t x, y, fps;
    uint32_t frame, command_frame;
    int64_t window_us, command_us;
    bool valid, command_valid;
} link41_info_t;

typedef struct {
    link41_info_t info;
    uint16_t x, y; // 原始质心坐标，单位 1/128 像素
    uint8_t seq;
    uint8_t energy;
    bool spot;
    bool online;
    uint32_t frames, bad_checks, discontinuities;
    int64_t received_us;
} link41_sample_t;

typedef struct {
    uint8_t data[LINK41_SIZE];
    unsigned used;
    link41_sample_t latest;
} link41_parser_t;

bool link41_feed(link41_parser_t *parser, uint8_t byte, int64_t now);
void link41_expire(link41_sample_t *sample, int64_t now);
