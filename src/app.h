#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>

#include "frame.h"

#define APP_VERSION       5U
#define APP_STATUS_SIZE   20U

#define MSG_PING          0x01U
#define MSG_GET_STATUS    0x02U
#define MSG_RESET_STATS   0x03U
#define MSG_CONTROL_STEP  0x04U /* ref, angle [rad] -> voltage [V], float32 */
#define MSG_CONTROL_RESET 0x05U /* clears the controller state */
#define MSG_CONTROL_Q15   0x06U /* ref, angle -> voltage, int16, scaled as in control_q15.h */
#define MSG_RESPONSE_FLAG 0x80U
#define MSG_NACK          0xFFU

#define NACK_UNKNOWN_TYPE 1U
#define NACK_BAD_LENGTH   2U

typedef struct {
    uint32_t uptime_ms;
    uint16_t latency_min; /* 48 MHz cycles */
    uint16_t latency_max;
    uint16_t exec_max;
    uint16_t overruns;
    uint16_t uart_errors;
    uint16_t dropped;
    uint16_t bad_frames;
    uint8_t clock_source; /* 1: HSE, 0: HSI */
} app_status_t;

/* Fills in the response to a request. Returns true if statistics must be reset. */
bool app_handle(const frame_t *req, const app_status_t *status, frame_t *resp);

#endif
