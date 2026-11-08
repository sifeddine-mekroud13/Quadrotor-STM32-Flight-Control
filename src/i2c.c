/* Blocking I2C1 master, PB6 = SCL, PB7 = SDA, 400 kHz */
#include "stm32f4xx.h"
#include "board.h"
#include "i2c.h"

#define I2C_TIMEOUT 20000

static int wait_sr1(uint32_t flag)
{
    for (int t = 0; t < I2C_TIMEOUT; t++) {
        uint32_t sr1 = I2C1->SR1;
        if (sr1 & flag)
            return 0;
        if (sr1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO))
            break;
    }
    I2C1->SR1 = 0;
    I2C1->CR1 |= I2C_CR1_STOP;
    return -1;
}

static void clear_addr(void)
{
    (void)I2C1->SR1;
    (void)I2C1->SR2;
}

static int start(uint8_t addr_rw)
{
    /* let a previous STOP finish first */
    for (int t = 0; t < I2C_TIMEOUT && (I2C1->CR1 & I2C_CR1_STOP); t++)
        ;
    I2C1->CR1 |= I2C_CR1_START;
    if (wait_sr1(I2C_SR1_SB))
        return -1;
    I2C1->DR = addr_rw;
    return wait_sr1(I2C_SR1_ADDR);
}

void i2c_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    /* PB6, PB7: AF4, open drain, pull-up, high speed */
    GPIOB->MODER   = (GPIOB->MODER & ~(0xFu << 12)) | (0xAu << 12);
    GPIOB->OTYPER |= (1u << 6) | (1u << 7);
    GPIOB->OSPEEDR |= (0xFu << 12);
    GPIOB->PUPDR   = (GPIOB->PUPDR & ~(0xFu << 12)) | (0x5u << 12);
    GPIOB->AFR[0]  = (GPIOB->AFR[0] & ~(0xFFu << 24)) | (0x44u << 24);

    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    I2C1->CR2 = APB1_HZ / 1000000u;
    I2C1->CCR = I2C_CCR_FS | (APB1_HZ / (3u * 400000u));
    I2C1->TRISE = (APB1_HZ / 1000000u) * 300u / 1000u + 1u;
    I2C1->CR1 = I2C_CR1_PE;
}

int i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (start(addr << 1))
        return -1;
    clear_addr();

    I2C1->DR = reg;
    if (wait_sr1(I2C_SR1_TXE))
        return -1;
    I2C1->DR = val;
    if (wait_sr1(I2C_SR1_BTF))
        return -1;

    I2C1->CR1 |= I2C_CR1_STOP;
    return 0;
}

int i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int len)
{
    if (len <= 0)
        return -1;

    if (start(addr << 1))
        return -1;
    clear_addr();
    I2C1->DR = reg;
    if (wait_sr1(I2C_SR1_BTF))
        return -1;

    if (start((addr << 1) | 1))
        return -1;

    if (len == 1) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        clear_addr();
        I2C1->CR1 |= I2C_CR1_STOP;
        if (wait_sr1(I2C_SR1_RXNE))
            return -1;
        buf[0] = I2C1->DR;
        return 0;
    }

    I2C1->CR1 |= I2C_CR1_ACK;
    clear_addr();

    for (int i = 0; i < len; i++) {
        if (wait_sr1(I2C_SR1_RXNE))
            return -1;
        buf[i] = I2C1->DR;
        /* NACK and STOP right after the second to last byte */
        if (i == len - 2) {
            I2C1->CR1 &= ~I2C_CR1_ACK;
            I2C1->CR1 |= I2C_CR1_STOP;
        }
    }
    return 0;
}
