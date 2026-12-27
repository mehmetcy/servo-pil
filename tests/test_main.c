/* Unit tests that run on the PC. Requirement IDs: docs/requirements.md */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app.h"
#include "control.h"
#include "control_q15.h"
#include "crc16.h"
#include "frame.h"
#include "tick.h"

static int failures;
static int checks;

#define CHECK(cond)                                                   \
    do {                                                              \
        checks++;                                                     \
        if (!(cond)) {                                                \
            failures++;                                               \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
        }                                                             \
    } while (0)

static int feed(frame_parser_t *p, const uint8_t *data, size_t len, uint32_t now)
{
    int complete = 0;

    for (size_t i = 0; i < len; i++) {
        complete += frame_parser_push(p, data[i], now) ? 1 : 0;
    }
    return complete;
}

static frame_t make_frame(uint8_t type, uint8_t len)
{
    frame_t f = {.type = type, .seq = 7, .len = len};

    for (uint8_t i = 0; i < len; i++) {
        f.payload[i] = (uint8_t)(0xA0U + i); /* includes the SOF byte */
    }
    return f;
}

static void test_crc_reference(void)
{
    CHECK(crc16((const uint8_t *)"123456789", 9) == 0x29B1);
    CHECK(crc16(NULL, 0) == 0xFFFF);
}

/* The same vector is checked by tools/servo_link.py selftest. */
static void test_known_vector(void)
{
    const uint8_t expected[] = {0xA5, 0x02, 0x01, 0x07, 0x10, 0x20, 0xBA, 0x81};
    frame_t f = {.type = MSG_PING, .seq = 7, .len = 2, .payload = {0x10, 0x20}};
    uint8_t buf[FRAME_MAX_SIZE];

    CHECK(frame_encode(&f, buf, sizeof buf) == sizeof expected);
    CHECK(memcmp(buf, expected, sizeof expected) == 0);
}

static void test_round_trip_all_lengths(void)
{
    frame_parser_t p;
    uint8_t buf[FRAME_MAX_SIZE];

    frame_parser_init(&p);
    for (uint8_t len = 0; len <= FRAME_MAX_PAYLOAD; len++) {
        frame_t f = make_frame(MSG_PING, len);
        size_t n = frame_encode(&f, buf, sizeof buf);

        CHECK(n == (size_t)len + FRAME_OVERHEAD);
        CHECK(feed(&p, buf, n, 0) == 1);
        CHECK(p.frame.type == f.type && p.frame.seq == f.seq && p.frame.len == len);
        CHECK(memcmp(p.frame.payload, f.payload, len) == 0);
    }
    CHECK(p.bad_frames == 0);
}

static void test_encode_limits(void)
{
    uint8_t buf[FRAME_MAX_SIZE];
    frame_t f = make_frame(MSG_PING, 4);

    CHECK(frame_encode(&f, buf, 9) == 0);
    CHECK(frame_encode(&f, buf, 10) == 10);
    f.len = FRAME_MAX_PAYLOAD + 1;
    CHECK(frame_encode(&f, buf, sizeof buf) == 0);
}

/* SRV-013, SRV-014: every single-bit error is rejected, the next frame is accepted. */
static void test_single_bit_errors(void)
{
    uint8_t good[FRAME_MAX_SIZE];
    uint8_t bad[FRAME_MAX_SIZE];
    frame_t f = make_frame(MSG_PING, 12);
    size_t n = frame_encode(&f, good, sizeof good);

    for (size_t bit = 0; bit < n * 8; bit++) {
        frame_parser_t p;

        frame_parser_init(&p);
        memcpy(bad, good, n);
        bad[bit / 8] ^= (uint8_t)(1U << (bit % 8));
        CHECK(feed(&p, bad, n, 100) == 0);
        frame_parser_poll(&p, 100 + FRAME_TIMEOUT_MS);
        CHECK(p.bad_frames >= 1);
        CHECK(feed(&p, good, n, 100 + FRAME_TIMEOUT_MS) == 1);
    }
}

/* SRV-014 */
static void test_truncated_frame(void)
{
    uint8_t buf[FRAME_MAX_SIZE];
    frame_t f = make_frame(MSG_PING, 8);
    size_t n = frame_encode(&f, buf, sizeof buf);

    for (size_t cut = 1; cut < n; cut++) {
        frame_parser_t p;

        frame_parser_init(&p);
        CHECK(feed(&p, buf, cut, 50) == 0);
        CHECK(feed(&p, buf, n, 50 + FRAME_TIMEOUT_MS) == 1);
        CHECK(p.bad_frames == 1);
    }
}

static void test_timeout_edges(void)
{
    uint8_t buf[FRAME_MAX_SIZE];
    frame_t f = make_frame(MSG_PING, 1);
    size_t n = frame_encode(&f, buf, sizeof buf);
    uint32_t start = UINT32_MAX - 5U; /* the millisecond counter wraps mid-frame */
    frame_parser_t p;

    frame_parser_init(&p);
    CHECK(feed(&p, buf, 3, start) == 0);
    frame_parser_poll(&p, start + FRAME_TIMEOUT_MS - 1U);
    CHECK(p.bad_frames == 0);
    CHECK(feed(&p, &buf[3], n - 3, start + FRAME_TIMEOUT_MS - 1U) == 1);

    /* An idle line is not an error. */
    frame_parser_poll(&p, start + 100000U);
    CHECK(p.bad_frames == 0);
}

static void test_noise_and_bad_length(void)
{
    const uint8_t noise[] = {0x00, 0xFF, 0x13, 0x37};
    const uint8_t bad_len[] = {FRAME_SOF, FRAME_MAX_PAYLOAD + 1};
    uint8_t buf[FRAME_MAX_SIZE];
    frame_t f = make_frame(MSG_PING, 3);
    size_t n = frame_encode(&f, buf, sizeof buf);
    frame_parser_t p;

    frame_parser_init(&p);
    CHECK(feed(&p, noise, sizeof noise, 0) == 0);
    CHECK(p.bad_frames == 0);
    CHECK(feed(&p, bad_len, sizeof bad_len, 0) == 0);
    CHECK(p.bad_frames == 1);
    CHECK(feed(&p, buf, n, 0) == 1);
}

static void test_app_ping(void)
{
    app_status_t st = {0};
    frame_t req = make_frame(MSG_PING, FRAME_MAX_PAYLOAD);
    frame_t resp;

    CHECK(!app_handle(&req, &st, &resp));
    CHECK(resp.type == 0x81 && resp.seq == 7 && resp.len == FRAME_MAX_PAYLOAD);
    CHECK(memcmp(resp.payload, req.payload, FRAME_MAX_PAYLOAD) == 0);
}

static void test_app_status(void)
{
    const uint8_t expected[APP_STATUS_SIZE] = {
        0x78, 0x56, 0x34, 0x12, 0x02, 0x01, 0x04, 0x03, 0x06, 0x05,
        0x08, 0x07, 0x0A, 0x09, 0x0C, 0x0B, 0x0E, 0x0D, 0x01, APP_VERSION};
    app_status_t st = {0x12345678, 0x0102, 0x0304, 0x0506, 0x0708, 0x090A, 0x0B0C, 0x0D0E, 1};
    frame_t req = make_frame(MSG_GET_STATUS, 0);
    frame_t resp;

    CHECK(!app_handle(&req, &st, &resp));
    CHECK(resp.type == 0x82 && resp.len == APP_STATUS_SIZE);
    CHECK(memcmp(resp.payload, expected, sizeof expected) == 0);
}

static void test_app_reset(void)
{
    app_status_t st = {0};
    frame_t req = make_frame(MSG_RESET_STATS, 0);
    frame_t resp;

    CHECK(app_handle(&req, &st, &resp));
    CHECK(resp.type == 0x83 && resp.len == 0);
}

/* SRV-016 */
static void test_app_nack(void)
{
    const uint8_t cases[][3] = {
        {0x55, 0, NACK_UNKNOWN_TYPE},
        {MSG_GET_STATUS, 1, NACK_BAD_LENGTH},
        {MSG_RESET_STATS, 1, NACK_BAD_LENGTH},
        {MSG_CONTROL_STEP, 7, NACK_BAD_LENGTH},
        {MSG_CONTROL_RESET, 1, NACK_BAD_LENGTH},
        {MSG_CONTROL_Q15, 8, NACK_BAD_LENGTH},
    };
    app_status_t st = {0};

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        frame_t req = make_frame(cases[i][0], cases[i][1]);
        frame_t resp;

        CHECK(!app_handle(&req, &st, &resp));
        CHECK(resp.type == MSG_NACK && resp.seq == 7 && resp.len == 2);
        CHECK(resp.payload[0] == cases[i][0] && resp.payload[1] == cases[i][2]);
    }
}

/* Stand-ins for tick.c, which needs the board. */
static control_t tick_control;
static control_q15_t tick_control_q15;

float tick_control_step(float ref, float measured)
{
    return control_step(&tick_control, ref, measured);
}

int16_t tick_control_step_q15(int16_t ref, int16_t measured)
{
    return control_q15_step(&tick_control_q15, ref, measured);
}

void tick_control_reset(void)
{
    tick_control = (control_t){0};
    tick_control_q15 = (control_q15_t){0};
}

/* Output of the first step after a reset. */
static float first_step(float ref, float measured)
{
    control_t c = {0};
    return control_step(&c, ref, measured);
}

static bool near(float a, float b)
{
    return fabsf(a - b) < 1e-3F;
}

/* SRV-004 */
static void test_control_limits(void)
{
    CHECK(near(first_step(0.05F, 0.0F), (CONTROL_KP + CONTROL_KI * CONTROL_TS) * 0.05F));
    CHECK(near(first_step(0.0F, 0.05F), (CONTROL_KP + CONTROL_KI * CONTROL_TS) * -0.05F));
    CHECK(first_step(1.0F, 0.0F) == CONTROL_VMAX);
    CHECK(first_step(0.0F, 1.0F) == -CONTROL_VMAX);
    CHECK(first_step(0.05F, 0.05F) == 0.0F); /* no kick from a nonzero start angle */
}

static void test_control_integral(void)
{
    control_t c = {0};
    float u = 0.0F;

    for (int i = 0; i < 100; i++) {
        u = control_step(&c, 0.01F, 0.0F);
    }
    CHECK(near(u, (CONTROL_KP * 0.01F) + (CONTROL_KI * 0.01F * 0.1F)));
    u = control_step(&c, 0.0F, 0.0F);
    CHECK(near(u, CONTROL_KI * 0.01F * 0.1F)); /* kept after the error is gone */
}

static void test_control_derivative(void)
{
    control_t c = {0};
    float u = 0.0F;

    for (int i = 0; i < 100; i++) { /* the reference follows, so only D acts */
        float angle = 0.001F * (float)i;
        u = control_step(&c, angle, angle);
    }
    CHECK(near(u, -CONTROL_KD * 1.0F)); /* 1 rad/s */
}

static void test_control_anti_windup(void)
{
    const float side[2] = {1.0F, -1.0F};

    for (int k = 0; k < 2; k++) {
        control_t c = {0};
        for (int i = 0; i < 1000; i++) { /* jammed for 1 s */
            CHECK(control_step(&c, side[k] * 0.1745F, 0.0F) == side[k] * CONTROL_VMAX);
        }
        CHECK(c.integral == 0.0F);
        /* must still integrate in the direction that leaves the limit */
        c.integral = side[k] * 20.0F;
        (void)control_step(&c, side[k] * -0.01F, 0.0F);
        CHECK(fabsf(c.integral) < 20.0F);
    }
}

static void test_control_faulty_input(void)
{
    const float bad[] = {NAN, INFINITY, -INFINITY, 1e38F, -10.1F};
    control_t c = {0};

    (void)control_step(&c, 0.05F, 0.01F);
    control_t before = c;
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        CHECK(control_step(&c, bad[i], 0.0F) == 0.0F);
        CHECK(control_step(&c, 0.0F, bad[i]) == 0.0F);
        CHECK(c.integral == before.integral && c.derivative == before.derivative &&
              c.previous == before.previous);
    }
}

static float app_control_step(float ref, float measured)
{
    const float in[2] = {ref, measured};
    app_status_t st = {0};
    frame_t req = make_frame(MSG_CONTROL_STEP, 8);
    frame_t resp;
    float u;

    memcpy(req.payload, in, sizeof in);
    CHECK(!app_handle(&req, &st, &resp));
    CHECK(resp.type == (MSG_CONTROL_STEP | MSG_RESPONSE_FLAG) && resp.len == 4);
    memcpy(&u, resp.payload, sizeof u);
    return u;
}

static void app_control_reset(void)
{
    app_status_t st = {0};
    frame_t req = make_frame(MSG_CONTROL_RESET, 0);
    frame_t resp;

    CHECK(!app_handle(&req, &st, &resp));
    CHECK(resp.type == (MSG_CONTROL_RESET | MSG_RESPONSE_FLAG) && resp.len == 0);
}

static void test_app_control(void)
{
    control_t c = {0};

    app_control_reset();
    for (int i = 0; i < 5; i++) { /* the state is kept between messages */
        CHECK(app_control_step(0.05F, 0.02F) == control_step(&c, 0.05F, 0.02F));
    }
    app_control_reset();
    CHECK(app_control_step(0.05F, 0.02F) == first_step(0.05F, 0.02F));
}

static void test_app_control_q15(void)
{
    app_status_t st = {0};
    frame_t req = {.type = MSG_CONTROL_Q15, .seq = 7, .len = 4, .payload = {0xE8, 0x03, 0x18, 0xFC}};
    frame_t resp;
    control_q15_t c = {0};

    app_control_reset();
    CHECK(!app_handle(&req, &st, &resp)); /* 1000 and -1000 */
    CHECK(resp.type == 0x86 && resp.seq == 7 && resp.len == 2);
    CHECK((int16_t)(resp.payload[0] | (resp.payload[1] << 8)) == control_q15_step(&c, 1000, -1000));
}

static void test_q15_conversion(void)
{
    CHECK(q15_from_angle(1.0F) == 16384 && q15_from_angle(-1.0F) == -16384);
    CHECK(q15_from_angle(5.0F) == INT16_MAX && q15_from_angle(-5.0F) == INT16_MIN);
    CHECK(q15_to_volts(24576) == CONTROL_VMAX);
}

/* The sum is far above 16 bits here; a wrong order of limiting would flip the sign. */
static void test_q15_limits(void)
{
    const int16_t angles[] = {INT16_MIN, -2860, 0, 2860, INT16_MAX};

    for (size_t r = 0; r < 5; r++) {
        for (size_t m = 0; m < 5; m++) {
            control_q15_t c = {0};
            int16_t expected = (r > m) ? 24576 : ((r < m) ? -24576 : 0);
            CHECK(control_q15_step(&c, angles[r], angles[m]) == expected);
        }
    }
}

/* An error of one LSB must still integrate, equally in both directions. */
static void test_q15_small_error(void)
{
    control_q15_t up = {0};
    control_q15_t down = {0};
    int16_t u = 0;
    int16_t d = 0;

    for (int i = 0; i < 10000; i++) {
        u = control_q15_step(&up, 1, 0);
        d = control_q15_step(&down, 0, 1);
    }
    CHECK(u == 394); /* 18.75 + 10000 * 0.0375 LSB */
    CHECK(up.integral == -down.integral && abs(u + d) <= 1);
}

static void test_q15_anti_windup(void)
{
    control_q15_t c = {0};

    for (int i = 0; i < 1000; i++) {
        CHECK(control_q15_step(&c, 2860, 0) == 24576);
    }
    CHECK(c.integral == 0);
}

int main(void)
{
    test_crc_reference();
    test_known_vector();
    test_round_trip_all_lengths();
    test_encode_limits();
    test_single_bit_errors();
    test_truncated_frame();
    test_timeout_edges();
    test_noise_and_bad_length();
    test_app_ping();
    test_app_status();
    test_app_reset();
    test_app_nack();
    test_control_limits();
    test_control_integral();
    test_control_derivative();
    test_control_anti_windup();
    test_control_faulty_input();
    test_app_control();
    test_app_control_q15();
    test_q15_conversion();
    test_q15_limits();
    test_q15_small_error();
    test_q15_anti_windup();

    printf("%d checks, %d failures\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
