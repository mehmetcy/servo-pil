#include "board.h"

#include "stm32f0xx.h"

#define HSE_START_ATTEMPTS 100000UL
#define LED_PIN            5U /* PA5, LD2 */

static bool clock_is_hse;

/* Called by the startup code before main. The clock is set up in board_init. */
void SystemInit(void)
{
}

/* 48 MHz: 8 MHz from the ST-LINK (HSE bypass) x 6, or HSI/2 x 12 if it is absent. */
static void clock_init(void)
{
    uint32_t pll = RCC_CFGR_PLLSRC_HSI_DIV2 | RCC_CFGR_PLLMUL12;

    RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    for (uint32_t i = 0U; (i < HSE_START_ATTEMPTS) && !clock_is_hse; i++) {
        clock_is_hse = (RCC->CR & RCC_CR_HSERDY) != 0U;
    }
    if (clock_is_hse) {
        pll = RCC_CFGR_PLLSRC_HSE_PREDIV | RCC_CFGR_PLLMUL6;
    } else {
        RCC->CR &= ~RCC_CR_HSEON;
    }

    FLASH->ACR = FLASH_ACR_LATENCY | FLASH_ACR_PRFTBE;
    RCC->CFGR2 = 0U; /* PREDIV = 1 */
    RCC->CFGR = pll; /* AHB and APB prescalers = 1 */
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}

void board_init(void)
{
    clock_init();

    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    (void)RCC->AHBENR;
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << (LED_PIN * 2U))) | (1UL << (LED_PIN * 2U));
}

bool board_clock_is_hse(void)
{
    return clock_is_hse;
}

void board_led_toggle(void)
{
    GPIOA->ODR ^= 1UL << LED_PIN;
}
