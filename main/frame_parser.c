/**
 * @file frame_parser.c
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-06
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "frame_parser.h"

enum parser_state {
    HEADER_FIRST,   // 等待第一个 0xFF
    HEADER_SECOND,  // 已经收到一个 FF，等第二个 FF
    COUNT_HIGH,     // count 高字节
    COUNT_LOW,      // count 低字节
    CONTROL_BODY, CONTROL_CRC_HIGH, CONTROL_CRC_LOW,
    MARKED_COUNT_HIGH, MARKED_COUNT_LOW, MARKED_ON_TICKS, MARKED_OFF_TICKS,
    MARKED_FLAGS, MARKED_CRC_HIGH, MARKED_CRC_LOW,
    COORDINATES,    // 收集单个点的 4 字节 XY
    LASER_MAGIC_L,  // count=0，期待 'L' (0x4c)
    LASER_MAGIC_S,  // 收到 L，期待 'S' (0x53)
    LASER_OPCODE,   // 收到 LS，等待激光命令码
    BRIGHTNESS_VALUE, BRIGHTNESS_CHECK, BRIGHTNESS_END,
    LASER_CHECK     // 等待校验字节
};

enum { LASER_ON_OPCODE = 0xa5, LASER_OFF_OPCODE = 0x5a };

/**
 * @brief 把两个字节拼成一个大端（Big-Endian）16 位无符号整数
 * 
 * @param bytes 
 * @return uint16_t 
 */
static uint16_t read_be16(const uint8_t *bytes)
{
    return ((uint16_t)bytes[0] << 8) | bytes[1];
}

static uint16_t crc16_byte(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)byte << 8;
    for (unsigned i = 0; i < 8; ++i) {
        crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

uint16_t frame_crc(const uint8_t *data, size_t size)
{
    uint16_t crc = UINT16_MAX;
    while (size--) {
        crc = crc16_byte(crc, *data++);
    }
    return crc;
}

/**
 * @brief 复合字面量初始化，把整个 `parser` 结构体覆盖重置
 * 
 * @param parser 
 * @param points 
 * @note  其余成员（`state`、`count`、`index`、`data_bytes`、`laser_opcode`、`xy[]`）会被零初始化； 解析器回到干净初始状态，准备接收下一帧。
 */
void frame_parser_reset(frame_parser_t *parser, galvo_point_t *points)
{
    *parser = (frame_parser_t){ .points = points };
}


/**
 * @brief 一次喂入一个字节，状态机驱动
 * 
 * @param parser 
 * @param byte 
 * @return uint16_t 
 */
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
        parser->timing = (galvo_timing_t){0};
        if (parser->count > 0 && parser->count <= GALVO_MAX_POINTS) {
            parser->state = COORDINATES;
        } else if (parser->count == 0) {
            // 点数 0 不属于坐标协议，后接固定标记与命令校验。
            parser->state = LASER_MAGIC_L;
        } else if (parser->count == CONTROL_TYPE) {
            parser->crc = crc16_byte(crc16_byte(UINT16_MAX, CONTROL_TYPE >> 8), byte);
            parser->state = CONTROL_BODY;
        } else if (parser->count == GALVO_MARKED_FRAME) {
            parser->timing.marked = true;
            parser->invalid_flags = false;
            parser->crc = crc16_byte(crc16_byte(UINT16_MAX, 0xff), 0xfe);
            parser->state = MARKED_COUNT_HIGH;
        } else if (parser->count == UINT16_MAX) {
            // 连续 FF 中，最后两个字节仍可能是下一个帧头。
            parser->state = COUNT_HIGH;
        } else {
            parser->state = byte == 0xff ? HEADER_SECOND : HEADER_FIRST;
        }
        break;
    case CONTROL_BODY:
        ((uint8_t *)&parser->request)[parser->data_bytes++] = byte;
        parser->crc = crc16_byte(parser->crc, byte);
        if (parser->data_bytes == sizeof(parser->request)) {
            parser->state = CONTROL_CRC_HIGH;
        }
        break;
    case CONTROL_CRC_HIGH:
        parser->received_crc = (uint16_t)byte << 8;
        parser->state = CONTROL_CRC_LOW;
        break;
    case CONTROL_CRC_LOW:
        parser->state = HEADER_FIRST;
        return (parser->received_crc | byte) == parser->crc ? FRAME_CONTROL : 0;
    case MARKED_COUNT_HIGH:
        parser->count = (uint16_t)byte << 8;
        parser->crc = crc16_byte(parser->crc, byte);
        parser->state = MARKED_COUNT_LOW;
        break;
    case MARKED_COUNT_LOW:
        parser->count |= byte;
        parser->crc = crc16_byte(parser->crc, byte);
        parser->state = parser->count > 0 && parser->count <= GALVO_MAX_POINTS
            ? MARKED_ON_TICKS : (byte == 0xff ? HEADER_SECOND : HEADER_FIRST);
        break;
    case MARKED_ON_TICKS:
        parser->timing.on_ticks = byte;
        parser->crc = crc16_byte(parser->crc, byte);
        parser->state = MARKED_OFF_TICKS;
        break;
    case MARKED_OFF_TICKS:
        parser->timing.off_ticks = byte;
        parser->crc = crc16_byte(parser->crc, byte);
        parser->state = COORDINATES;
        break;
    case MARKED_FLAGS:
        parser->crc = crc16_byte(parser->crc, byte);
        parser->invalid_flags |= (byte & ~GALVO_POINT_LIGHT) != 0;
        parser->points[parser->index++].flags = byte;
        parser->state = parser->index == parser->count ? MARKED_CRC_HIGH : COORDINATES;
        break;
    case MARKED_CRC_HIGH:
        parser->received_crc = (uint16_t)byte << 8;
        parser->state = MARKED_CRC_LOW;
        break;
    case MARKED_CRC_LOW:
        parser->received_crc |= byte;
        parser->state = HEADER_FIRST;
        if (!parser->invalid_flags && parser->received_crc == parser->crc) {
            return parser->count;
        }
        break;
    case COORDINATES:
        if (parser->timing.marked) {
            parser->crc = crc16_byte(parser->crc, byte);
        }
        parser->xy[parser->data_bytes++] = byte;
        if (parser->data_bytes == sizeof(parser->xy)) {
            parser->data_bytes = 0;
            parser->points[parser->index] = (galvo_point_t) {
                .x = read_be16(parser->xy),
                .y = read_be16(parser->xy + 2),
            };
            if (parser->timing.marked) {
                parser->state = MARKED_FLAGS;
            } else if (++parser->index == parser->count) {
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
        parser->state = byte == 0x42 ? BRIGHTNESS_VALUE : byte == 0x53 ? LASER_OPCODE :
            (byte == 0xff ? HEADER_SECOND : HEADER_FIRST);
        break;
    case BRIGHTNESS_VALUE:
        parser->laser_opcode = byte;
        parser->state = BRIGHTNESS_CHECK;
        break;
    case BRIGHTNESS_CHECK:
        parser->state = (byte ^ parser->laser_opcode) == UINT8_MAX ? BRIGHTNESS_END :
            (byte == 0xff ? HEADER_SECOND : HEADER_FIRST);
        break;
    case BRIGHTNESS_END:
        parser->state = byte == 0xff ? HEADER_SECOND : HEADER_FIRST;
        if (byte == 0xa5) {
            parser->brightness = parser->laser_opcode;
            return FRAME_LASER_BRIGHTNESS;
        }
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
