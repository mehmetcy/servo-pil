#include "uart.h"

#include "board.h"
#include "stm32f0xx.h"

#define BUF_SIZE 128U /* power of two, at most 128 */
#define BUF_MASK (BUF_SIZE - 1U)

/*
 * Single-producer, single-consumer queues: only the writer changes head and only
 * the reader changes tail, so there is no need to disable interrupts.
 */
static volatile uint8_t rx_buf[BUF_SIZE];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile uint8_t tx_buf[BUF_SIZE];
static volatile uint8_t tx_head;
static volatile uint8_t tx_tail;
static volatile uint16_t line_errors;
static volatile uint16_t rx_dropped;
static uint16_t tx_dropped;

static uint16_t saturating_add(uint16_t a, uint16_t b)
{
    uint32_t sum = (uint32_t)a + b;

    return (sum > UINT16_MAX) ? (uint16_t)UINT16_MAX : (uint16_t)sum;
}

static uint8_t used(uint8_t head, uint8_t tail)
{
    return (uint8_t)(head - tail);
}

void USART2_IRQHandler(void)
{
    uint32_t isr = USART2->ISR;

    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) != 0U) {
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF;
        line_errors = saturating_add(line_errors, 1U);
    }
    if ((isr & USART_ISR_RXNE) != 0U) {
        uint8_t byte = (uint8_t)USART2->RDR;
        uint8_t head = rx_head;

        if (used(head, rx_tail) < BUF_SIZE) {
            rx_buf[head & BUF_MASK] = byte;
            rx_head = (uint8_t)(head + 1U);
        } else {
            rx_dropped = saturating_add(rx_dropped, 1U);
        }
    }
    if (((isr & USART_ISR_TXE) != 0U) && ((USART2->CR1 & USART_CR1_TXEIE) != 0U)) {
        uint8_t tail = tx_tail;

        if (tail != tx_head) {
            USART2->TDR = tx_buf[tail & BUF_MASK];
            tx_tail = (uint8_t)(tail + 1U);
        } else {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

void uart_init(void)
{
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    /* PA2 = TX, PA3 = RX, AF1. Pull-up on RX keeps an undriven line idle. */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~0x0000FF00UL) | 0x00001100UL;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 6)) | (1UL << 6);
    GPIOA->MODER = (GPIOA->MODER & ~0x000000F0UL) | 0x000000A0UL;

    USART2->BRR = (BOARD_CLOCK_HZ + (UART_BAUD / 2U)) / UART_BAUD;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

    NVIC_SetPriority(USART2_IRQn, 2U);
    NVIC_EnableIRQ(USART2_IRQn);
}

bool uart_read(uint8_t *byte)
{
    uint8_t tail = rx_tail;

    if (tail == rx_head) {
        return false;
    }
    *byte = rx_buf[tail & BUF_MASK];
    rx_tail = (uint8_t)(tail + 1U);
    return true;
}

bool uart_write(const uint8_t *data, size_t len)
{
    uint8_t head = tx_head;

    if (len > (size_t)(BUF_SIZE - used(head, tx_tail))) {
        tx_dropped = saturating_add(tx_dropped, 1U);
        return false;
    }
    for (size_t i = 0U; i < len; i++) {
        tx_buf[head & BUF_MASK] = data[i];
        head = (uint8_t)(head + 1U);
    }
    tx_head = head;
    USART2->CR1 |= USART_CR1_TXEIE;
    return true;
}

uint16_t uart_errors(void)
{
    return line_errors;
}

uint16_t uart_dropped(void)
{
    return saturating_add(rx_dropped, tx_dropped);
}
