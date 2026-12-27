#include "frame.h"

#include "crc16.h"

static void reject(frame_parser_t *p)
{
    p->state = PARSER_SOF;
    if (p->bad_frames < UINT16_MAX) {
        p->bad_frames++;
    }
}

void frame_parser_init(frame_parser_t *p)
{
    *p = (frame_parser_t){0};
}

void frame_parser_poll(frame_parser_t *p, uint32_t now_ms)
{
    if ((p->state != PARSER_SOF) && ((now_ms - p->last_byte_ms) >= FRAME_TIMEOUT_MS)) {
        reject(p);
    }
}

bool frame_parser_push(frame_parser_t *p, uint8_t byte, uint32_t now_ms)
{
    bool complete = false;

    frame_parser_poll(p, now_ms);
    p->last_byte_ms = now_ms;

    switch (p->state) {
    case PARSER_SOF:
        if (byte == FRAME_SOF) {
            p->crc = CRC16_INIT;
            p->index = 0U;
            p->state = PARSER_LEN;
        }
        break;
    case PARSER_LEN:
        if (byte > FRAME_MAX_PAYLOAD) {
            reject(p);
        } else {
            p->frame.len = byte;
            p->crc = crc16_update(p->crc, byte);
            p->state = PARSER_TYPE;
        }
        break;
    case PARSER_TYPE:
        p->frame.type = byte;
        p->crc = crc16_update(p->crc, byte);
        p->state = PARSER_SEQ;
        break;
    case PARSER_SEQ:
        p->frame.seq = byte;
        p->crc = crc16_update(p->crc, byte);
        p->state = (p->frame.len > 0U) ? PARSER_PAYLOAD : PARSER_CRC_LOW;
        break;
    case PARSER_PAYLOAD:
        p->frame.payload[p->index] = byte;
        p->index++;
        p->crc = crc16_update(p->crc, byte);
        if (p->index >= p->frame.len) {
            p->state = PARSER_CRC_LOW;
        }
        break;
    case PARSER_CRC_LOW:
        p->crc_low = byte;
        p->state = PARSER_CRC_HIGH;
        break;
    case PARSER_CRC_HIGH:
        if ((((uint32_t)byte << 8) | p->crc_low) == p->crc) {
            p->state = PARSER_SOF;
            complete = true;
        } else {
            reject(p);
        }
        break;
    default:
        reject(p);
        break;
    }
    return complete;
}

size_t frame_encode(const frame_t *f, uint8_t *out, size_t out_size)
{
    size_t total = (size_t)f->len + FRAME_OVERHEAD;

    if ((f->len > FRAME_MAX_PAYLOAD) || (out_size < total)) {
        return 0U;
    }
    out[0] = FRAME_SOF;
    out[1] = f->len;
    out[2] = f->type;
    out[3] = f->seq;
    for (size_t i = 0U; i < f->len; i++) {
        out[4U + i] = f->payload[i];
    }

    uint16_t crc = crc16(&out[1], (size_t)f->len + 3U);
    out[total - 2U] = (uint8_t)(crc & 0xFFU);
    out[total - 1U] = (uint8_t)(crc >> 8);
    return total;
}
