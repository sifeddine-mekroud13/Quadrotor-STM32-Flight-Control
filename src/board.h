#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

/* STM32F411 BlackPill: 25 MHz HSE, run at 96 MHz */
#define SYSCLK_HZ   96000000u
#define APB1_HZ     48000000u
#define TIM_APB1_HZ 96000000u   /* APB1 timers run at 2x when APB1 is divided */

void board_init(void);
uint32_t millis(void);
void delay_ms(uint32_t ms);

void led_set(int on);
void led_toggle(void);

#endif
