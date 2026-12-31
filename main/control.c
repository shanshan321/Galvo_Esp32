#include "control.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && sizeof(control_request_t) == 18, "wire format");

static uint16_t get16(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | p[1];
}

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = value >> 8;
    p[1] = value;
}

static float get_float(const uint8_t *p)
{
    uint32_t bits = ((uint32_t)get16(p) << 16) | get16(p + 2);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void put_float(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put16(p, bits >> 16);
    put16(p + 2, bits);
}

void control_init(control_state_t *state)
{
    *state = (control_state_t) {
        .mode = MODE_DRAW,
        .target = {200 * 128, 200 * 128},
        .limits = {0, UINT16_MAX, 0, UINT16_MAX},
    };
}

uint8_t control_apply(control_state_t *state, const control_request_t *req)
{
    const uint8_t *p = req->data;
    static const uint8_t lengths[] = {0, 0, 1, 4, 1, 16, 8, 16, 1, 1, 5, 0};
    if (!req->opcode || req->opcode >= sizeof(lengths)) return RESULT_UNKNOWN;
    for (unsigned i = lengths[req->opcode]; i < CONTROL_DATA_SIZE; ++i) {
        if (p[i]) return RESULT_INVALID;
    }
    switch (req->opcode) {
    case CMD_RAW:
    case CMD_STATUS:
        break;
    case CMD_MODE:
        if (p[0] == MODE_AIM) return RESULT_RESERVED;
        if (p[0] > MODE_TRACK) return RESULT_INVALID;
        if (state->mode != p[0]) {
            state->mode = p[0];
            state->running = false;
        }
        break;
    case CMD_TARGET:
        if (get16(p) >= 400 * 128 || get16(p + 2) >= 400 * 128) return RESULT_INVALID;
        state->target[0] = get16(p);
        state->target[1] = get16(p + 2);
        break;
    case CMD_RUN:
        if (state->mode != MODE_TRACK) return RESULT_MODE;
        if (p[0] > 1) return RESULT_INVALID;
        state->running = p[0] != 0;
        break;
    case CMD_PI:
    case CMD_CALIBRATION: {
        float v[4];
        for (unsigned i = 0; i < 4; ++i) {
            v[i] = get_float(p + 4 * i);
            if (!isfinite(v[i]) || (req->opcode == CMD_PI && v[i] < 0)) return RESULT_INVALID;
        }
        if (req->opcode == CMD_PI) {
            memcpy(state->pi, v, sizeof(v));
        } else {
            const double det = (double)v[0] * v[3] - (double)v[1] * v[2];
            if (det == 0) return RESULT_INVALID;
            memcpy(state->matrix, v, sizeof(v));
            state->calibrated = true;
        }
        break;
    }
    case CMD_LIMITS:
        if (get16(p) >= get16(p + 2) || get16(p + 4) >= get16(p + 6)) return RESULT_INVALID;
        for (unsigned i = 0; i < 4; ++i) state->limits[i] = get16(p + 2 * i);
        break;
    case CMD_RESERVED:
        return RESULT_RESERVED;
    case CMD_WINDOW:
        if (!link41_window(p[0], get16(p + 1), get16(p + 3), state->window_packet))
            return RESULT_INVALID;
        break;
    case CMD_READ:
        if (p[0] != CMD_WINDOW && (p[0] < CMD_PI || p[0] > CMD_CALIBRATION)) return RESULT_INVALID;
        break;
    }
    return RESULT_OK;
}

void control_reply(const control_state_t *s, const control_request_t *req,
                   uint8_t result, uint8_t flags, uint8_t brightness,
                   uint32_t dac_xy, const link41_sample_t *camera, uint8_t reply[STATUS_SIZE])
{
    memset(reply, 0, STATUS_SIZE);
    put16(reply, 0xffff);
    put16(reply + 2, 0xfd81);
    reply[4] = req->opcode;
    reply[5] = req->seq;
    reply[6] = result;
    reply[7] = s->mode;
    // 2 表示已测到光斑，闭环尚未接管振镜。
    reply[8] = s->running ? (camera->spot ? 2 : 1) : 0;
    reply[9] = flags | (s->calibrated ? 8 : 0) |
        (camera->online ? 16 : 0) | (camera->spot ? 32 : 0);
    put16(reply + 10, s->target[0]);
    put16(reply + 12, s->target[1]);
    put16(reply + 14, dac_xy >> 16);
    put16(reply + 16, dac_xy);
    reply[18] = brightness;
    reply[19] = s->mode == MODE_TRACK;
    if (result == RESULT_OK && (req->opcode == CMD_WINDOW ||
        (req->opcode == CMD_READ && req->data[0] == CMD_WINDOW))) {
        const link41_info_t *a = &camera->info;
        reply[20] = CMD_WINDOW;
        reply[21] = (a->valid ? 1 : 0) | (a->command_valid ? 2 : 0);
        reply[22] = a->mode;
        put16(reply + 23, a->x);
        put16(reply + 25, a->y);
        reply[27] = a->command;
        reply[28] = a->result;
        put16(reply + 29, a->fps);
        put16(reply + 31, a->frame >> 16);
        put16(reply + 33, a->frame);
        put16(reply + 35, a->command_frame);
    } else if (result == RESULT_OK && req->opcode == CMD_READ) {
        reply[20] = req->data[0];
        for (unsigned i = 0; i < 4; ++i) {
            if (reply[20] == CMD_LIMITS) {
                put16(reply + 22 + 2 * i, s->limits[i]);
            } else {
                const float *v = reply[20] == CMD_PI ? s->pi : s->matrix;
                put_float(reply + 22 + 4 * i, v[i]);
            }
        }
    } else if (req->opcode == CMD_STATUS || req->opcode == 0) {
        reply[21] = 1; // LINK41 遥测布局版本
        put16(reply + 22, camera->spot ? camera->x : UINT16_MAX);
        put16(reply + 24, camera->spot ? camera->y : UINT16_MAX);
        reply[26] = camera->seq;
        reply[27] = camera->spot ? camera->energy : 0xff;
        put16(reply + 28, camera->frames >> 16);
        put16(reply + 30, camera->frames);
        put16(reply + 32, camera->bad_checks >> 16);
        put16(reply + 34, camera->bad_checks);
        put16(reply + 36, camera->discontinuities);
    }
    put16(reply + 38, frame_crc(reply + 2, 36));
}
