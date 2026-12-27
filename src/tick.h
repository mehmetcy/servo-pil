#ifndef TICK_H
#define TICK_H

#include <stdint.h>

#define TICK_HZ 1000UL

/* Times are in CPU cycles (48 MHz). */
typedef struct {
    uint16_t latency_min;
    uint16_t latency_max;
    uint16_t exec_max;
    uint16_t overruns;
} tick_stats_t;

void tick_init(void);
uint32_t tick_ms(void);
tick_stats_t tick_get_stats(void);
void tick_reset_stats(void); /* takes effect on the next tick */

/* Runs one control step inside the next tick interrupt and waits for the result
 * (at most one period). Call only from the main loop. */
float tick_control_step(float ref, float measured);
int16_t tick_control_step_q15(int16_t ref, int16_t measured);
void tick_control_reset(void); /* takes effect before the next control step */

#endif
