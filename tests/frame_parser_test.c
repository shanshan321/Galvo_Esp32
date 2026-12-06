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

static int verify_laser_commands(void)
{
    frame_parser_t parser;
    const uint8_t on[] = { 0xff, 0xff, 0, 0, 0x4c, 0x53, 0xa5, 0x5a };
    const uint8_t off[] = { 0xff, 0xff, 0, 0, 0x4c, 0x53, 0x5a, 0xa5 };
    const uint8_t bad_check[] = { 0xff, 0xff, 0, 0, 0x4c, 0x53, 0xa5, 0x5b };
    const uint8_t bad_opcode[] = { 0xff, 0xff, 0, 0, 0x4c, 0x53, 0x11, 0xee };
    const uint8_t coordinates[] = { 0xff, 0xff, 0, 2 };
    frame_parser_reset(&parser, points);

    // 命令可分段接收，只有最后一字节校验通过才产生事件。
    for (size_t i = 0; i + 1 < sizeof(on); ++i) {
        CHECK(frame_parser_byte(&parser, on[i]) == 0);
    }
    CHECK(frame_parser_byte(&parser, on[sizeof(on) - 1]) == FRAME_LASER_ON);
    CHECK(feed(&parser, off, sizeof(off)) == FRAME_LASER_OFF);
    for (size_t i = 0; i < sizeof(bad_check); ++i) {
        CHECK(frame_parser_byte(&parser, bad_check[i]) == 0);
    }
    for (size_t i = 0; i < sizeof(bad_opcode); ++i) {
        CHECK(frame_parser_byte(&parser, bad_opcode[i]) == 0);
    }

    CHECK(feed(&parser, on, sizeof(on) - 1) == 0);
    frame_parser_reset(&parser, points);
    CHECK(frame_parser_byte(&parser, on[sizeof(on) - 1]) == 0);

    // 激光命令字节出现在坐标负载中时，只作为 XY 数据处理。
    CHECK(feed(&parser, coordinates, sizeof(coordinates)) == 0);
    for (size_t i = 0; i < sizeof(on); ++i) {
        CHECK(frame_parser_byte(&parser, on[i]) == (i + 1 == sizeof(on) ? 2 : 0));
    }
    CHECK(points[0].x == 0xffff && points[0].y == 0);
    CHECK(points[1].x == 0x4c53 && points[1].y == 0xa55a);
    CHECK(feed(&parser, off, sizeof(off)) == FRAME_LASER_OFF);

    // 遇到下一条帧头时，从未完成的命令中重新同步。
    CHECK(feed(&parser, on, sizeof(on) - 1) == 0);
    CHECK(feed(&parser, off, sizeof(off)) == FRAME_LASER_OFF);
    return 0;
}

static int verify_brightness(void)
{
    frame_parser_t parser;
    frame_parser_reset(&parser, points);
    for (unsigned level = 0; level < 256; ++level) {
        uint8_t cmd[] = {0xff, 0xff, 0, 0, 0x4c, 0x42, level, level ^ 0xff, 0xa5};
        for (size_t i = 0; i + 1 < sizeof(cmd); ++i)
            CHECK(frame_parser_byte(&parser, cmd[i]) == 0);
        CHECK(frame_parser_byte(&parser, 0xa5) == FRAME_LASER_BRIGHTNESS);
        CHECK(parser.brightness == level);
        cmd[7] ^= 1;
        for (size_t i = 0; i < sizeof(cmd); ++i)
            CHECK(frame_parser_byte(&parser, cmd[i]) == 0);
        frame_parser_reset(&parser, points);
        cmd[7] ^= 1;
        cmd[8] = 0;
        CHECK(feed(&parser, cmd, sizeof(cmd)) == 0);
        cmd[8] = 0xa5;
        CHECK(feed(&parser, cmd, sizeof(cmd)) == FRAME_LASER_BRIGHTNESS);
        // 半条命令被超时清除后，尾部不能触发亮度事件。
        CHECK(feed(&parser, cmd, 8) == 0);
        frame_parser_reset(&parser, points);
        CHECK(frame_parser_byte(&parser, 0xa5) == 0);
    }
    return 0;
}

int main(void)
{
    const int frames = verify_frames();
    if (frames != 0) return frames;
    const int laser = verify_laser_commands();
    return laser != 0 ? laser : verify_brightness();
}
