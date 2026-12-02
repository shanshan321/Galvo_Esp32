#include "frame_parser.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

static galvo_point_t points[GALVO_MAX_POINTS];

static uint16_t feed(frame_parser_t *parser, const uint8_t *bytes, size_t size)
{
    uint16_t count = 0;
    for (size_t i = 0; i < size; ++i) {
        count = frame_parser_byte(parser, bytes[i]);
    }
    return count;
}

int verify_frames(void)
{
    frame_parser_t parser;
    const uint8_t single[] = { 0xff, 0xff, 0x00, 0x01, 0x12, 0x34, 0xff, 0xff };
    const uint8_t invalid[] = { 0xff, 0xff, 0, 0, 0xff, 0xff, 0x61, 0xa9 };
    frame_parser_reset(&parser, points);

    // 逐个字节跨调用接收，最后一个字节到达前不会发布半帧。
    for (size_t i = 0; i + 1 < sizeof(single); ++i) {
        CHECK(frame_parser_byte(&parser, single[i]) == 0);
    }
    CHECK(frame_parser_byte(&parser, single[sizeof(single) - 1]) == 1);
    CHECK(points[0].x == 0x1234 && points[0].y == 0xffff);

    // 模拟超时或断线时清空半帧，再从下一条合法帧恢复。
    CHECK(feed(&parser, single, 6) == 0);
    frame_parser_reset(&parser, points);
    CHECK(feed(&parser, invalid, sizeof(invalid)) == 0);
    CHECK(feed(&parser, single, sizeof(single)) == 1);
    CHECK(feed(&parser, single, sizeof(single)) == 1);

    const uint8_t max_header[] = { 0xff, 0xff, GALVO_MAX_POINTS >> 8, GALVO_MAX_POINTS & 0xff };
    CHECK(feed(&parser, max_header, sizeof(max_header)) == 0);
    for (uint32_t i = 0; i < GALVO_MAX_POINTS; ++i) {
        const uint16_t y = 0xffff - i;
        const uint8_t coordinates[] = { i >> 8, i & 0xff, y >> 8, y & 0xff };
        const uint16_t completed = feed(&parser, coordinates, sizeof(coordinates));
        CHECK(completed == (i + 1 == GALVO_MAX_POINTS ? GALVO_MAX_POINTS : 0));
    }
    CHECK(points[0].x == 0 && points[0].y == 0xffff);
    CHECK(points[GALVO_MAX_POINTS - 1].x == GALVO_MAX_POINTS - 1);
    CHECK(points[GALVO_MAX_POINTS - 1].y == 0xffff - (GALVO_MAX_POINTS - 1));
    return 0;
}

int main(void)
{
    return verify_frames();
}
