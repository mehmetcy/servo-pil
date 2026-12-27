#include "app.h"
#include "board.h"
#include "frame.h"
#include "tick.h"
#include "uart.h"

#define LED_PERIOD_MS 500U

static app_status_t collect_status(const frame_parser_t *parser)
{
    tick_stats_t t = tick_get_stats();
    app_status_t s;

    s.uptime_ms = tick_ms();
    s.latency_min = t.latency_min;
    s.latency_max = t.latency_max;
    s.exec_max = t.exec_max;
    s.overruns = t.overruns;
    s.uart_errors = uart_errors();
    s.dropped = uart_dropped();
    s.bad_frames = parser->bad_frames;
    s.clock_source = board_clock_is_hse() ? 1U : 0U;
    return s;
}

static void answer(const frame_parser_t *parser)
{
    app_status_t status = collect_status(parser);
    frame_t resp;
    uint8_t out[FRAME_MAX_SIZE];

    if (app_handle(&parser->frame, &status, &resp)) {
        tick_reset_stats();
    }
    size_t len = frame_encode(&resp, out, sizeof out);
    if (len > 0U) {
        (void)uart_write(out, len); /* counted if it does not fit; the PC then times out */
    }
}

int main(void)
{
    static frame_parser_t parser;
    uint32_t led_ms = 0U;

    board_init();
    frame_parser_init(&parser);
    uart_init();
    tick_init();

    for (;;) {
        uint8_t byte;

        while (uart_read(&byte)) {
            if (frame_parser_push(&parser, byte, tick_ms())) {
                answer(&parser);
            }
        }
        frame_parser_poll(&parser, tick_ms());

        if ((tick_ms() - led_ms) >= LED_PERIOD_MS) {
            led_ms += LED_PERIOD_MS;
            board_led_toggle();
        }
    }
}
