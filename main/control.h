#pragma once
#include "frame_parser.h"
#include "link41.h"

enum { MODE_IDLE, MODE_DRAW, MODE_AIM, MODE_TRACK };
enum { CMD_STATUS = 1, CMD_MODE, CMD_TARGET, CMD_RUN, CMD_PI, CMD_LIMITS,
       CMD_CALIBRATION, CMD_RESERVED, CMD_READ, CMD_WINDOW, CMD_RAW };
enum { RESULT_OK, RESULT_UNKNOWN, RESULT_INVALID, RESULT_MODE, RESULT_RESERVED, RESULT_UART, RESULT_NO_DATA };
enum { STATUS_SIZE = 40 };

typedef struct {
    uint8_t mode;
    bool running;
    uint8_t window_packet[10];
    uint16_t target[2]; // 全靶面像素 × 128
    float pi[4];        // Kpx, Kix, Kpy, Kiy
    uint16_t limits[4]; // xmin, xmax, ymin, ymax
    float matrix[4];    // DAC 增量到像素增量，按行存放
    bool calibrated;
} control_state_t;

void control_init(control_state_t *state);
uint8_t control_apply(control_state_t *state, const control_request_t *req);
void control_reply(const control_state_t *state, const control_request_t *req,
                   uint8_t result, uint8_t flags, uint8_t brightness,
                   uint32_t dac_xy, const link41_sample_t *camera, uint8_t reply[STATUS_SIZE]);
