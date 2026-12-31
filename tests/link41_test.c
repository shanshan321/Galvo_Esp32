#include "control.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

static void checksum(uint8_t *frame)
{
    uint8_t sum = 0;
    for (unsigned i = 0; i < LINK41_SIZE - 1; ++i) sum += frame[i];
    frame[LINK41_SIZE - 1] = 0xff - sum;
}

static bool feed(link41_parser_t *p, const uint8_t *bytes, unsigned count, int64_t now)
{
    bool valid = false;
    for (unsigned i = 0; i < count; ++i) valid |= link41_feed(p, bytes[i], now);
    return valid;
}

int main(void)
{
    link41_parser_t p = {0};
    uint8_t frame[LINK41_SIZE] = {0xa5, 0xb4, 255, 0xd3, 0x40, 0x64, 0x20, 0x32};
    checksum(frame);
    CHECK(!link41_feed(&p, 0xa5, 0));
    CHECK(!feed(&p, frame, 11, 0));
    CHECK(feed(&p, frame + 11, LINK41_SIZE - 11, 100));
    CHECK(p.latest.online && p.latest.spot && p.latest.energy == 83);
    CHECK(p.latest.x == 25664 && p.latest.y == 12832);
    uint8_t *status = frame + (LINK41_SIZE == 19 ? 10 : 23);
    frame[2] = 0;
    status[0] = 0xe5;
    status[1] = 0xaa;
    status[5] = 200;
    frame[3] = 0;
    checksum(frame);
    CHECK(feed(&p, frame, LINK41_SIZE, 200));
    CHECK(!p.latest.spot && p.latest.discontinuities == 0);
    frame[LINK41_SIZE - 1] ^= 1;
    CHECK(!feed(&p, frame, LINK41_SIZE, 300));
    CHECK(p.latest.bad_checks == 1 && p.latest.received_us == 200);
    CHECK(!feed(&p, frame, 13, 400));
    frame[2] = 2;
    status[1] = 1;
    status[2] = 16;
    status[3] = 1;
    status[4] = 135;
    status[5] = 0;
    frame[3] = 0x80;
    checksum(frame);
    CHECK(feed(&p, frame, LINK41_SIZE, 500));
    CHECK(p.latest.spot && p.latest.discontinuities == 1 && p.latest.frames == 3);
    control_state_t state;
    control_init(&state);
    control_request_t req = {.opcode = CMD_WINDOW, .data = {1, 1, 16, 0, 135}};
    CHECK(control_apply(&state, &req) == RESULT_OK);
    uint8_t *tx = state.window_packet;
    CHECK(tx[3] == 0xe5 && tx[4] == 16 && tx[5] == 1 && tx[6] == 135 && tx[8] == 1);
    uint8_t sum = 0;
    for (int i = 0; i < 10; ++i) sum += tx[i];
    CHECK(sum == 255);
    CHECK(!link41_window(0, 4, 0, tx) && !link41_window(1, 1, 0, tx));
    CHECK(link41_window(2, 336, 336, tx) && !link41_window(2, 336, 337, tx));
    CHECK(!link41_window(3, 0, 0, tx));
    req = (control_request_t){.opcode = CMD_READ, .data = {CMD_WINDOW}};
    CHECK(control_apply(&state, &req) == RESULT_OK);
    uint8_t reply[STATUS_SIZE];
    control_reply(&state, &req, 0, 0, 0, 0, &p.latest, reply);
    CHECK(reply[20] == 10 && reply[21] == 3 && reply[22] == 1);
    CHECK(reply[23] == 1 && reply[24] == 16 && reply[26] == 135 && reply[34] == 3);
    CHECK(reply[27] == 0xe5 && reply[28] == 0xaa && reply[30] == 200);
    link41_expire(&p.latest, 100499);
    CHECK(p.latest.info.valid && !p.latest.info.command_valid);
    CHECK(p.latest.online);
    link41_expire(&p.latest, 100500);
    CHECK(!p.latest.online && !p.latest.spot && !p.latest.info.valid);
    frame[5] = 0xc8;
    checksum(frame);
    CHECK(feed(&p, frame, LINK41_SIZE, 101000));
    CHECK(p.latest.online && !p.latest.spot);
    return 0;
}
