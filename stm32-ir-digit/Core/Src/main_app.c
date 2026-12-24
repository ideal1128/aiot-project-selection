/2451279 高闻博/
/**
 * main_app.c -- Infrared scanning sensor and CNN model inference application module
 *
 * Hardware platform: STM32G0B1RBT6 main controller, 8‑channel TCRT5000 reflective infrared sensor array,
 * seven‑segment digital display hardware (GPIO PB0‑PB7).
 * Artificial intelligence component: Quantized INT8 CNN neural network, total of 11 output categories,
 * covering digits 0‑9 plus an invalid sample category, deployed using X‑CUBE‑AI toolchain.
 *
 * Runtime working sequence for each recognition cycle:
 *   1. Hold 2‑second waiting interval, giving time to place target character sample
 *   2. Acquire 100 data frames, each frame interval set to 50ms. Two groups of infrared LED are lit alternately,
 *      raw analog readings are fetched sequentially from ADC channel 0 ~ channel 7
 *   3. Execute per‑channel min‑max normalization calculation, keep consistent with normalization logic
 *      implemented inside IRDataset._normalize during offline model training
 *   4. Convert normalized floating‑point data within range [0,1] into INT8 data covering [-128, 127]
 *      via rounding arithmetic, copy converted values into neural network input buffer memory
 *   5. Trigger model forward computation by calling ai_network_run()
 *   6. Carry out argmax search on INT8 type inference output result, transmit predicted digit 0‑9
 *      or invalid flag character 'i' over serial port
 */
#include "stm32g0b1xx.h"
#include <stdlib.h>
#include "network.h"
#include "network_data_params.h"
#include "main.h"

/* ===== USART1 serial port peripheral configuration (PA9 pin, Alternate Function 1, baud 115200,
 * internal HSI 16MHz clock source, BRR register value configured as 139) ===== */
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

/* ===== Simple software delay function, approximate 1ms time base under 16MHz clock ===== */
static void delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++)
        for (volatile uint32_t j = 0; j < 4000; j++) __asm("nop");
}

/* ===== ADC peripheral initialization and single‑channel reading interface ===== */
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

/* HAL stub note: huart1, hdma_adc1 handles are generated inside main.c by STM32CubeMX,
 * no duplicate definition required here. X‑CUBE‑AI runtime library resolves these symbols
 * linking with main.c at compile stage. */

/* ===== Neural network related runtime variables ===== */
static ai_handle network = AI_HANDLE_NULL;
static ai_buffer *net_input = NULL;
static ai_buffer *net_output = NULL;
static uint8_t *g_activation_buf = NULL;

#define FRAME_COUNT  100  /* Total sampling frames, 5 seconds total sampling duration with 50ms interval */
#define NUM_CHANNELS 8    /* Quantity of connected TCRT5000 infrared sensing channels */
#define NUM_CLASSES  11   /* Output categories: digit 0‑9 plus invalid classification label */

static int ai_setup(void) {
    g_activation_buf = (uint8_t *)malloc(AI_NETWORK_DATA_ACTIVATIONS_SIZE);
    if (g_activation_buf == NULL) {
        uart_puts("Malloc fail\r\n");
        return -1;
    }
    ai_handle acts[1] = { (ai_handle)g_activation_buf };
    ai_error err = ai_network_create_and_init(&network, acts, NULL);
    if (err.type != AI_ERROR_NONE || network == AI_HANDLE_NULL) {
        uart_puts("AI err=");
        uart_putn(err.type);
        uart_puts("\r\n");
        free(g_activation_buf);
        g_activation_buf = NULL;
        return -1;
    }
    ai_u16 n_in = 0, n_out = 0;
    net_input  = ai_network_inputs_get(network, &n_in);
    net_output = ai_network_outputs_get(network, &n_out);
    return (n_in > 0 && n_out > 0) ? 0 : -1;
}

/* 8‑way infrared LED hardware grouping configuration, GPIOC bit0‑bit7 drive infrared emitting diodes */
static const uint8_t grp_a_led = (1<<4)|(1<<6)|(1<<3)|(1<<1);
static const uint8_t grp_b_led = (1<<5)|(1<<7)|(1<<2)|(1<<0);

/* PB0‑PB7 controls seven‑segment tube segment signals. Display logic is not activated in current firmware,
 * GPIO initialization codes are reserved for follow‑up function expansion. */
static void seg_gpio_init(void) {
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
    GPIOB->MODER &= ~(0xFFFFU << (0 * 2));
    GPIOB->MODER  |=  (0x5555U << (0 * 2));
    GPIOB->ODR = 0x00;
}

static void ir_led_gpio_init(void) {
    RCC->IOPENR |= RCC_IOPENR_GPIOCEN;
    GPIOC->MODER &= ~(0xFFFFU << (0 * 2));
    GPIOC->MODER  |=  (0x5555U << (0 * 2));
    GPIOC->ODR = 0x00;
}

void main_app_init(void) {
    uart_init();
    ir_led_gpio_init();
    seg_gpio_init();
    adc_init();
    uart_puts("\r\n=== IR Scanner + CNN (INT8) ===\r\n");
    /* LED self‑check procedure: turn on all eight infrared LEDs for 2 seconds */
    uart_puts("Testing LEDs...\r\n");
    GPIOC->ODR = 0xFF;
    delay_ms(2000);
    GPIOC->ODR = 0x00;
    uart_puts("LED test done\r\n");
    uart_puts("AI init...\r\n");
    if (ai_setup() == 0) {
        uart_puts("AI ready\r\n");
    } else {
        uart_puts("AI FAIL\r\n");
        while (1);
    }
}

void main_app_loop(void) {
    static uint16_t scan_frame[FRAME_COUNT][NUM_CHANNELS];
    int frame_idx = 0;
    uart_puts("Ready to sample in 2s...\r\n");
    delay_ms(2000);
    uart_puts("Sampling...\r\n");
    frame_idx = 0;
    /* Complete collection of defined total frame quantity */
    while (frame_idx < FRAME_COUNT) {
        /* Light up group‑A infrared emitters */
        GPIOC->ODR = grp_a_led;
        for (volatile int d = 0; d < 2000; d++);
        uint16_t a0 = adc_read(4);
        uint16_t a1 = adc_read(6);
        uint16_t a2 = adc_read(3);
        uint16_t a3 = adc_read(1);
        /* Light up group‑B infrared emitters */
        GPIOC->ODR = grp_b_led;
        for (volatile int d = 0; d < 2000; d++);
        uint16_t b0 = adc_read(5);
        uint16_t b1 = adc_read(7);
        uint16_t b2 = adc_read(2);
        uint16_t b3 = adc_read(0);
        GPIOC->ODR = 0x00;
        scan_frame[frame_idx][0] = a0;
        scan_frame[frame_idx][1] = b0;
        scan_frame[frame_idx][2] = a1;
        scan_frame[frame_idx][3] = b1;
        scan_frame[frame_idx][4] = a2;
        scan_frame[frame_idx][5] = b2;
        scan_frame[frame_idx][6] = a3;
        scan_frame[frame_idx][7] = b3;
        frame_idx++;
        /* Output raw ADC measurement every ten frames, for debug observation */
        if (frame_idx % 10 == 0) {
            uart_puts("f");
            uart_putn(frame_idx);
            uart_putc(':');
            uart_putn(a0); uart_putc(',');
            uart_putn(b0); uart_putc(',');
            uart_putn(a1); uart_putc(',');
            uart_putn(b1); uart_putc(',');
            uart_putn(a2); uart_putc(',');
            uart_putn(b2); uart_putc(',');
            uart_putn(a3); uart_putc(',');
            uart_putn(b3);
            uart_puts("\r\n");
        }
        delay_ms(50);  /* Each sampling frame interval is 50ms, gather 100 frames within 5 seconds */
    }

    /* ===== Neural network inference processing stage ===== */
    uart_puts("scan done, normalize...\r\n");
    /* Channel‑wise min‑max normalization operation, consistent with offline dataset preprocessing */
    uint16_t min_val[NUM_CHANNELS], max_val[NUM_CHANNELS];
    for (int i = 0; i < NUM_CHANNELS; i++) {
        min_val[i] = scan_frame[0][i];
        max_val[i] = scan_frame[0][i];
    }
    for (int f = 1; f < FRAME_COUNT; f++) {
        for (int i = 0; i < NUM_CHANNELS; i++) {
            if (scan_frame[f][i] < min_val[i]) min_val[i] = scan_frame[f][i];
            if (scan_frame[f][i] > max_val[i]) max_val[i] = scan_frame[f][i];
        }
    }
    /* Map normalized floating‑point value range [0,1] into INT8 data space [-128,127], adopt round‑off calculation */
    int8_t *in_data = (int8_t *)net_input[0].data;
    for (int f = 0; f < FRAME_COUNT; f++) {
        for (int i = 0; i < NUM_CHANNELS; i++) {
            float range = (float)(max_val[i] - min_val[i]);
            if (range < 1.0f) range = 1.0f;
            float val = ((float)scan_frame[f][i] - min_val[i]) / range;
            if (val < 0.0f) val = 0.0f;
            if (val > 1.0f) val = 1.0f;
            float scaled = val * 255.0f - 128.0f;
            in_data[f * NUM_CHANNELS + i] = (int8_t)(scaled + 0.5f);
        }
    }
    uart_puts("cube‑ai run...\r\n");
    ai_i32 ret = ai_network_run(network, net_input, net_output);
    uart_puts("ret=");
    uart_putn((uint32_t)ret);
    uart_puts("\r\n");
    if (ret == 1) {
        /* Find index of maximum value from INT8 inference output (argmax operation) */
        int8_t *out_data = (int8_t *)net_output[0].data;
        int pred = 0;
        int8_t max_v = out_data[0];
        for (int i = 1; i < NUM_CLASSES; i++) {
            if (out_data[i] > max_v) {
                max_v = out_data[i];
                pred = i;
            }
        }
        uart_puts(">>");
        uart_putc(pred < 10 ? ('0' + pred) : 'i');
        uart_puts("\r\n");
    } else {
        uart_puts("INF ERR\r\n");
    }
}
