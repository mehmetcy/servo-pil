#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>

#define BOARD_CLOCK_HZ 48000000UL

void board_init(void);
bool board_clock_is_hse(void);
void board_led_toggle(void);

#endif
