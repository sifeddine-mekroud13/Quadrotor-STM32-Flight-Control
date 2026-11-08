/*
 * ESC PWM on TIM3 at 400 Hz, 1 us resolution.
 * M1 PA6 (CH1), M2 PA7 (CH2), M3 PB0 (CH3), M4 PB1 (CH4)
 */
#include "stm32f4xx.h"
#include "board.h"
#include "config.h"
#include "mixer.h"
#include "motors.h"

static void write_us(const uint16_t us[4])
{
    TIM3->CCR1 = us[0];
    TIM3->CCR2 = us[1];
    TIM3->CCR3 = us[2];
    TIM3->CCR4 = us[3];
}

void motors_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    /* PA6, PA7, PB0, PB1: AF2 */
    GPIOA->MODER = (GPIOA->MODER & ~(0xFu << 12)) | (0xAu << 12);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFFu << 24)) | (0x22u << 24);
    GPIOB->MODER = (GPIOB->MODER & ~0xFu) | 0xAu;
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~0xFFu) | 0x22u;

    TIM3->PSC = TIM_APB1_HZ / 1000000u - 1;
    TIM3->ARR = 2500 - 1;
    /* PWM mode 1 with preload on all four channels */
    TIM3->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM3->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                  (6u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    motors_stop();
    TIM3->CR1 = TIM_CR1_ARPE;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;
}

void motors_stop(void)
{
    const uint16_t stop[4] = {MOTOR_STOP, MOTOR_STOP, MOTOR_STOP, MOTOR_STOP};
    write_us(stop);
}

void motors_mix(float throttle, float roll, float pitch, float yaw)
{
    float m[4];
    uint16_t us[4];

    mixer_mix(throttle, roll, pitch, yaw, m);
    for (int i = 0; i < 4; i++)
        us[i] = (uint16_t)(MOTOR_IDLE + m[i] * (MOTOR_MAX - MOTOR_IDLE));
    write_us(us);
}
