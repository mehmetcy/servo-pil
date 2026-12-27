#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* USART2, PA2/PA3: wired to the ST-LINK virtual COM port on the Nucleo. */
#define UART_BAUD 115200UL

void uart_init(void);
bool uart_read(uint8_t *byte);
bool uart_write(const uint8_t *data, size_t len); /* queues all of it or nothing */
uint16_t uart_errors(void);  /* framing, noise and hardware overrun */
uint16_t uart_dropped(void); /* RX bytes + TX frames lost to a full queue */

#endif
