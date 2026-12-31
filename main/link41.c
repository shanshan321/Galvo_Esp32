#include "link41.h"

bool link41_window(uint8_t mode, uint16_t x, uint16_t y, uint8_t packet[10])
{
    static const uint16_t limits[] = {0, 272, 336};
    if (mode > 2 || x % 4 || x > limits[mode] || y > limits[mode]) return false;
    const uint8_t data[] = {0xa6, 0x26, 10, 0xe5, x, x >> 8, y, y >> 8, mode};
    uint8_t sum = 0;
    for (unsigned i = 0; i < sizeof(data); ++i) sum += (packet[i] = data[i]);
    packet[9] = ~sum;
    return true;
}

void link41_expire(link41_sample_t *sample, int64_t now)
{
    if (now - sample->received_us >= LINK41_TIMEOUT_US) {
        sample->online = false;
        sample->spot = false;
    }
    link41_info_t *info = &sample->info;
    if (!sample->online || now - info->window_us >= LINK41_TIMEOUT_US) info->valid = false;
    if (!sample->online || now - info->command_us >= LINK41_TIMEOUT_US) info->command_valid = false;
}

bool link41_feed(link41_parser_t *parser, uint8_t byte, int64_t now)
{
    uint8_t *data = parser->data;
    if (parser->used == 0 && byte != 0xa5) return false;
    if (parser->used == 1 && byte != 0xb4) {
        parser->used = byte == 0xa5 ? 1 : 0;
        return false;
    }
    data[parser->used++] = byte;
    if (parser->used < LINK41_SIZE) return false;

    link41_sample_t *s = &parser->latest;
    uint8_t sum = 0;
    for (unsigned i = 0; i < LINK41_SIZE; ++i) sum += data[i];
    if (sum != 0xff) {
        ++s->bad_checks;
        // 截断帧可能已吞入下一帧的开头，保留最早的候选头。
        unsigned start = 1;
        while (start < LINK41_SIZE) {
            if (data[start] == 0xa5 &&
                (start + 1 == LINK41_SIZE || data[start + 1] == 0xb4)) break;
            ++start;
        }
        parser->used = LINK41_SIZE - start;
        for (unsigned i = 0; i < parser->used; ++i) data[i] = data[start + i];
        return false;
    }

    parser->used = 0;
    if (s->frames && data[2] != (uint8_t)(s->seq + 1)) ++s->discontinuities;
    ++s->frames;
    s->seq = data[2];
    link41_info_t *info = &s->info;
    const uint8_t *status = data + (LINK41_SIZE == 19 ? 10 : 23);
    const uint8_t page = s->seq & (LINK41_SIZE == 19 ? 7 : 3);
    if (page == 2) {
        info->mode = status[1] >= 2 ? 2 : status[1];
        info->x = status[2] | (status[3] << 8);
        info->y = status[4] | (status[5] << 8);
        info->frame = s->frames;
        info->window_us = now;
        info->valid = true;
    } else if (page == 0) {
        info->command = status[0];
        info->result = status[1];
        info->fps = status[5] | (status[6] << 8);
        info->command_frame = s->frames;
        info->command_us = now;
        info->command_valid = true;
    }
    s->energy = data[3] & 0x7f;
    s->x = data[4] | ((uint16_t)data[5] << 8);
    s->y = data[6] | ((uint16_t)data[7] << 8);
    s->spot = (data[3] & 0x80) && s->x < 400 * 128 && s->y < 400 * 128;
    s->received_us = now;
    s->online = true;
    return true;
}
