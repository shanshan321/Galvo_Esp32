#include "frame_parser.h"

enum parser_state {
    HEADER_FIRST, HEADER_SECOND, COUNT_HIGH, COUNT_LOW, COORDINATES,
    LASER_MAGIC_L, LASER_MAGIC_S, LASER_OPCODE, LASER_CHECK
};

enum { LASER_ON_OPCODE = 0xa5, LASER_OFF_OPCODE = 0x5a };

static uint16_t read_be16(const uint8_t *bytes)
{
    return ((uint16_t)bytes[0] << 8) | bytes[1];
}

void frame_parser_reset(frame_parser_t *parser, galvo_point_t *points)
{
    *parser = (frame_parser_t){ .points = points };
}

uint16_t frame_parser_byte(frame_parser_t *parser, uint8_t byte)
{
    switch (parser->state) {
    case HEADER_FIRST:
        if (byte == 0xff) {
            parser->state = HEADER_SECOND;
        }
        break;
    case HEADER_SECOND:
        parser->state = byte == 0xff ? COUNT_HIGH : HEADER_FIRST;
        break;
    case COUNT_HIGH:
        parser->count = (uint16_t)byte << 8;
        parser->state = COUNT_LOW;
        break;
    case COUNT_LOW:
        parser->count |= byte;
        parser->index = 0;
        parser->data_bytes = 0;
        if (parser->count > 0 && parser->count <= GALVO_MAX_POINTS) {
            parser->state = COORDINATES;
        } else if (parser->count == 0) {
            // 点数 0 不属于坐标协议，后接固定标记与命令校验。
            parser->state = LASER_MAGIC_L;
        } else if (parser->count == UINT16_MAX) {
            // 连续 FF 中，最后两个字节仍可能是下一个帧头。
            parser->state = COUNT_HIGH;
        } else {
            parser->state = byte == 0xff ? HEADER_SECOND : HEADER_FIRST;
        }
        break;
    case COORDINATES:
        parser->xy[parser->data_bytes++] = byte;
        if (parser->data_bytes == sizeof(parser->xy)) {
            parser->data_bytes = 0;
            parser->points[parser->index++] = (galvo_point_t) {
                .x = read_be16(parser->xy),
                .y = read_be16(parser->xy + 2),
            };
            if (parser->index == parser->count) {
                parser->state = HEADER_FIRST;
                return parser->count;
            }
        }
        break;
    case LASER_MAGIC_L:
        parser->state = byte == 0x4c ? LASER_MAGIC_S :
            (byte == 0xff ? HEADER_SECOND : HEADER_FIRST);
        break;
    case LASER_MAGIC_S:
        parser->state = byte == 0x53 ? LASER_OPCODE :
            (byte == 0xff ? HEADER_SECOND : HEADER_FIRST);
        break;
    case LASER_OPCODE:
        if (byte == LASER_ON_OPCODE || byte == LASER_OFF_OPCODE) {
            parser->laser_opcode = byte;
            parser->state = LASER_CHECK;
        } else {
            parser->state = byte == 0xff ? HEADER_SECOND : HEADER_FIRST;
        }
        break;
    case LASER_CHECK:
        parser->state = byte == 0xff ? HEADER_SECOND : HEADER_FIRST;
        if ((byte ^ parser->laser_opcode) == UINT8_MAX) {
            return parser->laser_opcode == LASER_ON_OPCODE ? FRAME_LASER_ON : FRAME_LASER_OFF;
        }
        break;
    }
    return 0;
}
