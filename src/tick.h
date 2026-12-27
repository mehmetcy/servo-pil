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

#endif
