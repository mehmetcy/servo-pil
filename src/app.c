#include "app.h"

#include <string.h>

#include "tick.h"

#define CONTROL_REQUEST_SIZE 8U
#define Q15_REQUEST_SIZE     4U

_Static_assert(sizeof(float) == 4U, "float must be 32 bits");

static uint8_t put_u16(uint8_t *out, uint8_t pos, uint16_t v)
{
    out[pos] = (uint8_t)(v & 0xFFU);
    out[pos + 1U] = (uint8_t)(v >> 8);
    return (uint8_t)(pos + 2U);
}

static void put_status(const app_status_t *s, frame_t *resp)
{
    uint8_t *p = resp->payload;
    uint8_t n = 0U;

    n = put_u16(p, n, (uint16_t)(s->uptime_ms & 0xFFFFU));
    n = put_u16(p, n, (uint16_t)(s->uptime_ms >> 16));
    n = put_u16(p, n, s->latency_min);
    n = put_u16(p, n, s->latency_max);
    n = put_u16(p, n, s->exec_max);
    n = put_u16(p, n, s->overruns);
    n = put_u16(p, n, s->uart_errors);
    n = put_u16(p, n, s->dropped);
    n = put_u16(p, n, s->bad_frames);
    p[n] = s->clock_source;
    p[n + 1U] = APP_VERSION;
    resp->len = APP_STATUS_SIZE;
}

static void put_nack(const frame_t *req, uint8_t reason, frame_t *resp)
{
    resp->type = MSG_NACK;
    resp->len = 2U;
    resp->payload[0] = req->type;
    resp->payload[1] = reason;
}

/* memcpy: the payload is not aligned, and the Cortex-M0 faults on unaligned access. */
static void put_control(const frame_t *req, frame_t *resp)
{
    float ref;
    float measured;

    (void)memcpy(&ref, &req->payload[0], sizeof ref);
    (void)memcpy(&measured, &req->payload[4], sizeof measured);

    float u = tick_control_step(ref, measured);
    (void)memcpy(&resp->payload[0], &u, sizeof u);
    resp->len = (uint8_t)sizeof u;
}

static void put_control_q15(const frame_t *req, frame_t *resp)
{
    int16_t ref;
    int16_t measured;

    (void)memcpy(&ref, &req->payload[0], sizeof ref);
    (void)memcpy(&measured, &req->payload[2], sizeof measured);

    int16_t u = tick_control_step_q15(ref, measured);
    (void)memcpy(&resp->payload[0], &u, sizeof u);
    resp->len = (uint8_t)sizeof u;
}

bool app_handle(const frame_t *req, const app_status_t *status, frame_t *resp)
{
    bool reset_stats = false;

    resp->type = (uint8_t)(req->type | MSG_RESPONSE_FLAG);
    resp->seq = req->seq;
    resp->len = 0U;

    switch (req->type) {
    case MSG_PING:
        resp->len = req->len;
        for (uint8_t i = 0U; i < req->len; i++) {
            resp->payload[i] = req->payload[i];
        }
        break;
    case MSG_GET_STATUS:
        if (req->len == 0U) {
            put_status(status, resp);
        } else {
            put_nack(req, NACK_BAD_LENGTH, resp);
        }
        break;
    case MSG_RESET_STATS:
        if (req->len == 0U) {
            reset_stats = true;
        } else {
            put_nack(req, NACK_BAD_LENGTH, resp);
        }
        break;
    case MSG_CONTROL_STEP:
        if (req->len == CONTROL_REQUEST_SIZE) {
            put_control(req, resp);
        } else {
            put_nack(req, NACK_BAD_LENGTH, resp);
        }
        break;
    case MSG_CONTROL_Q15:
        if (req->len == Q15_REQUEST_SIZE) {
            put_control_q15(req, resp);
        } else {
            put_nack(req, NACK_BAD_LENGTH, resp);
        }
        break;
    case MSG_CONTROL_RESET:
        if (req->len == 0U) {
            tick_control_reset();
        } else {
            put_nack(req, NACK_BAD_LENGTH, resp);
        }
        break;
    default:
        put_nack(req, NACK_UNKNOWN_TYPE, resp);
        break;
    }
    return reset_stats;
}
