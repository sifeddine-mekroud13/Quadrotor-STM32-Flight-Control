/*
 * PPM receiver input on PA1 (TIM2_CH2).
 * TIM2 counts in us and every rising edge is captured. The time between two
 * edges is one channel, see ppm.c for the decoding.
 */
#include "stm32f4xx.h"
#include "board.h"
#include "config.h"
#include "ppm.h"
#include "rc.h"

static volatile uint16_t channels[RC_CHANNELS];
static volatile uint32_t last_frame_ms;
static volatile int got_frame;

static ppm_decoder_t decoder;
static uint32_t last_edge;

void TIM2_IRQHandler(void)
{
    uint16_t frame[RC_CHANNELS];

    if (!(TIM2->SR & TIM_SR_CC2IF))
        return;

    uint32_t now = TIM2->CCR2;  /* reading CCR2 clears the flag */
    uint32_t width = now - last_edge;
    last_edge = now;

    if (ppm_feed(&decoder, width, frame)) {
        for (int i = 0; i < RC_CHANNELS; i++)
            channels[i] = frame[i];
        last_frame_ms = millis();
        got_frame = 1;
    }
}

void rc_init(void)
{
    for (int i = 0; i < RC_CHANNELS; i++)
        channels[i] = RC_MID;
    channels[CH_THROTTLE] = RC_MIN;
    channels[CH_ARM] = RC_MIN;
    ppm_reset(&decoder);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* PA1: AF1, pull-down */
    GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODER1) | GPIO_MODER_MODER1_1;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~GPIO_PUPDR_PUPD1) | GPIO_PUPDR_PUPD1_1;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFu << 4)) | (1u << 4);

    TIM2->PSC = TIM_APB1_HZ / 1000000u - 1;
    TIM2->ARR = 0xFFFFFFFF;
    TIM2->CCMR1 = TIM_CCMR1_CC2S_0 | (3u << TIM_CCMR1_IC2F_Pos); /* TI2, light filter */
    TIM2->CCER = TIM_CCER_CC2E;     /* rising edge */
    TIM2->DIER = TIM_DIER_CC2IE;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;

    NVIC_SetPriority(TIM2_IRQn, 1);
    NVIC_EnableIRQ(TIM2_IRQn);
}

int rc_ok(void)
{
    return got_frame && (millis() - last_frame_ms) < RC_TIMEOUT_MS;
}

uint16_t rc_get(int ch)
{
    return channels[ch];
}

float rc_stick(int ch)
{
    int v = (int)channels[ch] - RC_MID;

    if (v > RC_DEADBAND)
        v -= RC_DEADBAND;
    else if (v < -RC_DEADBAND)
        v += RC_DEADBAND;
    else
        return 0.0f;

    float s = (float)v / (RC_MAX - RC_MID - RC_DEADBAND);
    if (s > 1.0f)
        s = 1.0f;
    if (s < -1.0f)
        s = -1.0f;
    return s;
}

float rc_throttle(void)
{
    float t = (float)((int)channels[CH_THROTTLE] - RC_MIN) / (RC_MAX - RC_MIN);

    if (t < 0.0f)
        t = 0.0f;
    if (t > 1.0f)
        t = 1.0f;
    return t;
}
