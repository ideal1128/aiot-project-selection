/**
 * test_full_scan.c - UART + GPIO + ADC + 双组扫描
 * 基于已验证的 test_no_adc.c, 只增加 ADC 和扫描逻辑
 *
 * 扫描模式 (两组交替):
 *   组A: U5(PC4) U7(PC6) U9(PC3) U11(PC1) → ADC: PA4 PA6 PA3 PA1
 *   组B: U6(PC5) U8(PC7) U10(PC2) U12(PC0) → ADC: PA5 PA7 PA2 PA0
 */
#include "stm32g0b1xx.h"

static const uint8_t seg_digit[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66,
    0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

/* ===== UART ===== */
static void uart_init(void) {
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APBENR2 |= RCC_APBENR2_USART1EN;
    GPIOA->MODER &= ~(3U << (9 * 2));
    GPIOA->MODER |=  (2U << (9 * 2));
    GPIOA->AFR[1] &= ~(0xFU << ((9 - 8) * 4));
    GPIOA->AFR[1] |=  (1U << ((9 - 8) * 4));
    USART1->BRR = 139;
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;
}

static void uart_putc(char c) {
    while (!(USART1->ISR & USART_ISR_TXE_TXFNF));
    USART1->TDR = c;
}
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_putn(uint32_t n) {
    char buf[12]; int i = 0;
    if (n == 0) { uart_putc('0'); return; }
    while (n > 0) { buf[i++] = '0' + (n % 10); n /= 10; }
    while (i > 0) uart_putc(buf[--i]);
}

/* ===== Delay ===== */
static void delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++)
        for (volatile uint32_t j = 0; j < 4000; j++) __asm("nop");
}

/* ===== ADC (纯寄存器) ===== */
static void adc_init(void) {
    RCC->APBENR2 |= RCC_APBENR2_ADCEN;
    for (volatile int i = 0; i < 10000; i++);

    ADC1->CR = 0;
    ADC1->CFGR1 = 0;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;  /* PCLK/2 */
    ADC1->SMPR = 0x0003FFFF;  /* 所有8通道 SMP=111 (160.5 cyc) */

    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL);

    ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY));
}

static uint16_t adc_read(uint32_t ch) {
    ADC1->CHSELR = (1U << ch);
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    while (!(ADC1->ISR & ADC_ISR_EOC));
    return ADC1->DR;
}

/* ===== 校准基线 (黑/白原始ADC均值) ===== */
static const int32_t dark_val[8] = {4029, 73, 4065, 4051, 4054, 4053, 3993, 3924};
static const int32_t white_val[8] = {4094, 1543, 4091, 4082, 4093, 4093, 4094, 4093};

/* ===== 归一化: raw → 0-255 (黑=0, 白=255) ===== */
static uint8_t normalize(uint8_t idx, uint16_t raw) {
    int32_t d = dark_val[idx], w = white_val[idx];
    int32_t range = w - d;  /* 白 - 黑, 大部分为正(U6也为正) */
    if (range == 0) return 128;
    int32_t val = ((int32_t)raw - d) * 255 / range;
    if (val < 0) return 0;
    if (val > 255) return 255;
    return (uint8_t)val;
}

/* HAL 桩 (stm32g0xx_it.c 引用) */
void *hdma_adc1;
void *huart1;

/* ===== 主函数 ===== */
int main(void) {
    /* --- 以下完全复制自 test_no_adc.c (已验证能工作) --- */
    uart_init();

    RCC->IOPENR |= RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
    GPIOB->MODER &= ~(0xFFFFU << (0 * 2));
    GPIOB->MODER  |=  (0x5555U << (0 * 2));
    GPIOB->ODR = 0x00;
    GPIOC->MODER &= ~(0xFFFFU << (0 * 2));
    GPIOC->MODER  |=  (0x5555U << (0 * 2));
    GPIOC->ODR = 0x00;

    /* --- 仅增加: ADC 初始化 --- */
    adc_init();

    uart_puts("\r\n=== Full Scan v1 ===\r\n");

    /* 组A掩码: PC4(U5)+PC6(U7)+PC3(U9)+PC1(U11) = 0x5A */
    /* 组B掩码: PC5(U6)+PC7(U8)+PC2(U10)+PC0(U12) = 0xA5 */
    const uint8_t grp_a_led = (1<<4)|(1<<6)|(1<<3)|(1<<1);
    const uint8_t grp_b_led = (1<<5)|(1<<7)|(1<<2)|(1<<0);
    /* 组A ADC: CH4(PA4)+CH6(PA6)+CH3(PA3)+CH1(PA1) */
    /* 组B ADC: CH5(PA5)+CH7(PA7)+CH2(PA2)+CH0(PA0) */

    while (1) {
        /* 组A: 点亮 LED, 等待稳定, 读 ADC */
        GPIOC->ODR = grp_a_led;
        delay_ms(10);
        uint16_t a0 = adc_read(4);  /* U5 → PA4 */
        uint16_t a1 = adc_read(6);  /* U7 → PA6 */
        uint16_t a2 = adc_read(3);  /* U9 → PA3 */
        uint16_t a3 = adc_read(1);  /* U11 → PA1 */

        /* 组B: 点亮 LED, 等待稳定, 读 ADC */
        GPIOC->ODR = grp_b_led;
        delay_ms(10);
        uint16_t b0 = adc_read(5);  /* U6 → PA5 */
        uint16_t b1 = adc_read(7);  /* U8 → PA7 */
        uint16_t b2 = adc_read(2);  /* U10 → PA2 */
        uint16_t b3 = adc_read(0);  /* U12 → PA0 */

        GPIOC->ODR = 0x00;

        /* 串口输出原始值 (按 U5→U12 顺序) */
        uart_putn(a0); uart_putc(',');
        uart_putn(b0); uart_putc(',');
        uart_putn(a1); uart_putc(',');
        uart_putn(b1); uart_putc(',');
        uart_putn(a2); uart_putc(',');
        uart_putn(b2); uart_putc(',');
        uart_putn(a3); uart_putc(',');
        uart_putn(b3);
        uart_puts("\r\n");

        /* 数码管显示组号闪烁 */
        GPIOB->ODR = seg_digit[0];
        delay_ms(50);
        GPIOB->ODR = seg_digit[1];
        delay_ms(50);
    }
}
