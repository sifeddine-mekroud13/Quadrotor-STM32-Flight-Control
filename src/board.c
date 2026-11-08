#include "stm32f4xx.h"
#include "board.h"

static volatile uint32_t ms_ticks;

void SysTick_Handler(void)
{
    ms_ticks++;
}

static void clock_init(void)
{
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY))
        ;

    /* voltage scale 1 is needed above 84 MHz */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;

    FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN |
                 FLASH_ACR_LATENCY_3WS;

    /* 25 MHz / 25 * 192 / 2 = 96 MHz, USB clock 192 / 4 = 48 MHz */
    RCC->PLLCFGR = (25u << RCC_PLLCFGR_PLLM_Pos) |
                   (192u << RCC_PLLCFGR_PLLN_Pos) |
                   (0u << RCC_PLLCFGR_PLLP_Pos) |
                   RCC_PLLCFGR_PLLSRC_HSE |
                   (4u << RCC_PLLCFGR_PLLQ_Pos);

    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY))
        ;

    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
        ;
}

void board_init(void)
{
    clock_init();
    SysTick_Config(SYSCLK_HZ / 1000);

    /* PC13 onboard LED, active low */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    GPIOC->MODER = (GPIOC->MODER & ~GPIO_MODER_MODER13) | GPIO_MODER_MODER13_0;
    led_set(0);
}

uint32_t millis(void)
{
    return ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = ms_ticks;
    while (ms_ticks - start < ms)
        ;
}

void led_set(int on)
{
    GPIOC->BSRR = on ? GPIO_BSRR_BR13 : GPIO_BSRR_BS13;
}

void led_toggle(void)
{
    GPIOC->ODR ^= GPIO_ODR_OD13;
}
