/**
 * test_calibrate.c - 带软件校准的完整扫描
 *
 * 流程:
 *   1. 开机校准: 无纸时读每个传感器基线, 有纸时读白值
 *   2. 归一化: 每个传感器的输出映射到 0-255
 *   3. 串口输出校准后的灰度值
 *
 * 校准命令:
 *   C = 执行校准 (先无纸, 再放白纸)
 *   T = 单次扫描 (输出校准后灰度)
 *   S = 连续扫描
 *   R = 输出原始ADC值 (未校准)
 */
#include "stm32g0b1xx.h"

/* 扫描映射: U5→U12 顺序 */
static const uint8_t led_pin[8] = {4, 5, 6, 7, 3, 2, 1, 0};
static const uint8_t adc_ch[8]  = {4, 5, 6, 7, 3, 2, 1, 0};

/* 校准数据 */
static uint16_t cal_dark[8];   /* 无纸基线 */
static uint16_t cal_white[8];  /* 白纸值 */
static uint8_t  cal_done = 0;

/* ===== UART ===== */
static void uart_init(void) {
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APBENR2 |= RCC_APBENR2_USART1EN;
    GPIOA->MODER &= ~(3U << (9 * 2));
    GPIOA->MODER  |=  (2U << (9 * 2));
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

/* ===== ADC ===== */
static void adc_init(void) {
    RCC->APBENR2 |= RCC_APBENR2_ADCEN;
    for (volatile int i = 0; i < 10000; i++);
    ADC1->CR = 0;
    ADC1->CFGR1 = 0;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;
    ADC1->SMPR = 0x0003FFFF;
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
static uint16_t adc_avg(uint32_t ch, int n) {
    uint32_t sum = 0;
    for (int i = 0; i < n; i++) sum += adc_read(ch);
    return (uint16_t)(sum / n);
}

/* ===== 单通道扫描 (LED + ADC) ===== */
static uint16_t scan_one(uint8_t idx) {
    GPIOC->ODR = (1U << led_pin[idx]);
    delay_ms(10);
    uint16_t val = adc_avg(adc_ch[idx], 8);
    GPIOC->ODR = 0x00;
    delay_ms(2);
    return val;
}

/* ===== 归一化: 原始ADC → 0-255 ===== */
static uint8_t normalize(uint16_t raw, uint8_t idx) {
    if (!cal_done) return (uint8_t)(raw >> 4);
    int32_t range = (int32_t)cal_white[idx] - (int32_t)cal_dark[idx];
    if (range == 0) return 128;
    int32_t val = ((int32_t)raw - (int32_t)cal_dark[idx]) * 255 / range;
    if (val < 0) val = 0;
    if (val > 255) val = 255;
    return (uint8_t)val;
}

/* ===== 校准 ===== */
static void do_calibrate(void) {
    uart_puts("\r\n=== CALIBRATION ===\r\n");

    /* 步骤1: 无纸, 读暗态基线 */
    uart_puts("Step1: NO paper. Reading dark baseline...\r\n");
    delay_ms(1000);
    for (int i = 0; i < 8; i++) {
        cal_dark[i] = scan_one(i);
    }
    uart_puts("Dark: ");
    for (int i = 0; i < 8; i++) {
        uart_putn(cal_dark[i]);
        uart_putc(',');
    }
    uart_puts("\r\n");

    /* 步骤2: 放白纸, 读白值 */
    uart_puts("Step2: Place WHITE paper, then press any key...\r\n");
    /* 等待用户按键 */
    while (!(USART1->ISR & USART_ISR_RXNE_RXFNE));
    (void)USART1->RDR;

    for (int i = 0; i < 8; i++) {
        cal_white[i] = scan_one(i);
    }
    uart_puts("White: ");
    for (int i = 0; i < 8; i++) {
        uart_putn(cal_white[i]);
        uart_putc(',');
    }
    uart_puts("\r\n");

    /* 步骤3: 显示归一化结果 */
    uart_puts("Normalized (should be ~0 for black, ~255 for white):\r\n");
    for (int i = 0; i < 8; i++) {
        uint8_t norm = normalize(cal_white[i], i);
        uart_puts("U");
        uart_putc('0' + i + 5);
        uart_putc('=');
        uart_putn(norm);
        uart_putc(' ');
    }
    uart_puts("\r\n=== CAL DONE ===\r\n");
    cal_done = 1;
}

/* ===== GPIO ===== */
static void gpio_init(void) {
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
    GPIOB->MODER &= ~(0xFFFFU << (0 * 2));
    GPIOB->MODER  |=  (0x5555U << (0 * 2));
    GPIOB->ODR = 0x00;
    GPIOC->MODER &= ~(0xFFFFU << (0 * 2));
    GPIOC->MODER  |=  (0x5555U << (0 * 2));
    GPIOC->ODR = 0x00;
}

/* ===== 主函数 ===== */
int main(void) {
    uart_init();
    gpio_init();
    adc_init();

    uart_puts("\r\n=== IR Scanner Calibrated ===\r\n");
    uart_puts("CMD: C=calibrate T=scan S=continuous R=raw\r\n");

    uint8_t auto_scan = 0;
    uint8_t raw_mode = 0;

    while (1) {
        /* 串口命令 */
        if (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            char cmd = (char)(USART1->RDR);
            switch (cmd) {
                case 'C': case 'c': do_calibrate(); break;
                case 'T': case 't': {
                    /* 单次扫描 */
                    uint16_t raw[8];
                    for (int i = 0; i < 8; i++) raw[i] = scan_one(i);
                    for (int i = 0; i < 8; i++) {
                        if (raw_mode) {
                            uart_putn(raw[i]);
                        } else {
                            uart_putn(normalize(raw[i], i));
                        }
                        if (i < 7) uart_putc(',');
                    }
                    uart_puts("\r\n");
                    break;
                }
                case 'S': case 's':
                    auto_scan = 1;
                    uart_puts("AUTO ON\r\n");
                    break;
                case 'R': case 'r':
                    raw_mode = !raw_mode;
                    uart_puts(raw_mode ? "RAW MODE\r\n" : "NORM MODE\r\n");
                    break;
            }
        }

        /* 自动扫描 */
        if (auto_scan) {
            uint16_t raw[8];
            for (int i = 0; i < 8; i++) raw[i] = scan_one(i);
            for (int i = 0; i < 8; i++) {
                if (raw_mode) {
                    uart_putn(raw[i]);
                } else {
                    uart_putn(normalize(raw[i], i));
                }
                if (i < 7) uart_putc(',');
            }
            uart_puts("\r\n");
            delay_ms(50);
        }
    }
}
