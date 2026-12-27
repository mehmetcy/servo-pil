#include "tick.h"

#include <stdbool.h>

#include "board.h"
#include "control.h"
#include "control_q15.h"
#include "stm32f0xx.h"

#define TICK_PERIOD_CYCLES (BOARD_CLOCK_HZ / TICK_HZ)

static volatile uint32_t ms;
static volatile uint16_t latency_min = UINT16_MAX;
static volatile uint16_t latency_max;
static volatile uint16_t exec_max;
static volatile uint16_t overruns;
static volatile bool reset_request;

typedef enum { REQUEST_NONE, REQUEST_FLOAT, REQUEST_Q15 } request_t;

/* Mailbox: the main loop fills it and sets the request, the interrupt clears it. */
static volatile float control_ref;
static volatile float control_measured;
static volatile float control_output;
static volatile int16_t q15_ref;
static volatile int16_t q15_measured;
static volatile int16_t q15_output;
static volatile request_t control_request;
static volatile bool control_reset_request;

/*
 * TIM6 restarts from zero every period and counts at CPU speed, so CNT read on
 * entry is the interrupt latency itself. No separate measurement timer is needed.
 */
void TIM6_IRQHandler(void)
{
    static control_t control;
    static control_q15_t control_q15;
    uint16_t entry = (uint16_t)TIM6->CNT;

    TIM6->SR = ~TIM_SR_UIF;

    if (reset_request) {
        latency_min = UINT16_MAX;
        latency_max = 0U;
        exec_max = 0U;
        overruns = 0U;
        reset_request = false;
    }
    if (entry < latency_min) {
        latency_min = entry;
    }
    if (entry > latency_max) {
        latency_max = entry;
    }
    ms = ms + 1U;

    if (control_reset_request) {
        control = (control_t){0};
        control_q15 = (control_q15_t){0};
        control_reset_request = false;
    }
    if (control_request == REQUEST_FLOAT) {
        control_output = control_step(&control, control_ref, control_measured);
        control_request = REQUEST_NONE;
    } else if (control_request == REQUEST_Q15) {
        q15_output = control_q15_step(&control_q15, q15_ref, q15_measured);
        control_request = REQUEST_NONE;
    } else {
        /* no step requested */
    }

    /* Read CNT first: if UIF is still 0 afterwards, the value belongs to this period. */
    uint16_t exit = (uint16_t)TIM6->CNT;
    if ((TIM6->SR & TIM_SR_UIF) != 0U) {
        if (overruns < UINT16_MAX) {
            overruns = (uint16_t)(overruns + 1U);
        }
    } else {
        uint16_t exec = (uint16_t)(exit - entry);
        if (exec > exec_max) {
            exec_max = exec;
        }
    }
}

void tick_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->APB1ENR;

    TIM6->PSC = 0U;
    TIM6->ARR = TICK_PERIOD_CYCLES - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->DIER = TIM_DIER_UIE;

    NVIC_SetPriority(TIM6_IRQn, 0U); /* highest: the UART cannot delay control */
    NVIC_EnableIRQ(TIM6_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

uint32_t tick_ms(void)
{
    return ms;
}

tick_stats_t tick_get_stats(void)
{
    /* Each field is read atomically; disabling interrupts would add jitter. */
    tick_stats_t s;

    s.latency_min = latency_min;
    s.latency_max = latency_max;
    s.exec_max = exec_max;
    s.overruns = overruns;
    return s;
}

void tick_reset_stats(void)
{
    reset_request = true;
}

float tick_control_step(float ref, float measured)
{
    control_ref = ref;
    control_measured = measured;
    control_request = REQUEST_FLOAT;
    while (control_request != REQUEST_NONE) {
        /* the next tick answers */
    }
    return control_output;
}

int16_t tick_control_step_q15(int16_t ref, int16_t measured)
{
    q15_ref = ref;
    q15_measured = measured;
    control_request = REQUEST_Q15;
    while (control_request != REQUEST_NONE) {
        /* the next tick answers */
    }
    return q15_output;
}

void tick_control_reset(void)
{
    control_reset_request = true;
}
