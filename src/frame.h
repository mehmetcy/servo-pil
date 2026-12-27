#ifndef FRAME_H
#define FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* SOF | LEN | TYPE | SEQ | PAYLOAD[LEN] | CRC16 (little-endian) */
#define FRAME_SOF         0xA5U
#define FRAME_MAX_PAYLOAD 32U
#define FRAME_OVERHEAD    6U
#define FRAME_MAX_SIZE    (FRAME_MAX_PAYLOAD + FRAME_OVERHEAD)
#define FRAME_TIMEOUT_MS  20U

typedef struct {
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[FRAME_MAX_PAYLOAD];
} frame_t;

typedef enum {
    PARSER_SOF = 0,
    PARSER_LEN,
    PARSER_TYPE,
    PARSER_SEQ,
    PARSER_PAYLOAD,
    PARSER_CRC_LOW,
    PARSER_CRC_HIGH
} parser_state_t;

typedef struct {
    parser_state_t state;
    frame_t frame;
    uint8_t index;
    uint16_t crc;
    uint8_t crc_low;
    uint32_t last_byte_ms;
    uint16_t bad_frames; /* bad length, CRC mismatch or timeout */
} frame_parser_t;

void frame_parser_init(frame_parser_t *p);

/* Returns true when a valid frame completes; the result is in p->frame. */
bool frame_parser_push(frame_parser_t *p, uint8_t byte, uint32_t now_ms);

/* Drops a partial frame on timeout. Must be called even when no bytes arrive. */
void frame_parser_poll(frame_parser_t *p, uint32_t now_ms);

/* Returns the number of bytes written, or 0 if the frame does not fit. */
size_t frame_encode(const frame_t *f, uint8_t *out, size_t out_size);

#endif
