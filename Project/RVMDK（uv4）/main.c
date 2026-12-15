/**
 * @file    main.c
 * @brief   STM32F103VET6 USART1 command control for RGB LED / buzzer
 *
 * 1) SysTick 1ms interrupt time base (replaces the inaccurate polling delay).
 * 2) Serial command, executed after idle time CMD_IDLE_MS (500ms):
 *        '1' -> RGB LED on (all RGB = white)
 *        '2' -> buzzer on
 *        '0' -> RGB LED and buzzer both off
 * 3) Each command is echoed back so the serial monitor shows what was received.
 *
 * Hardware (edit section 2 of main.h if your wiring differs):
 *   USART1_TX=PA9, USART1_RX=PA10, 115200-8-N-1
 *   RGB LED: PB0(R)/PB1(G)/PB5(B), active low
 *   Buzzer : PA8, active high
 */
#include "main.h"

/* ============================================================
 * Global state (shared between ISR and main loop, volatile)
 * ============================================================ */
static volatile char     g_last_ch = 0U;   /* most recent command char */
static volatile uint8_t  g_has_new = 0U;   /* 1 = new command pending */
static volatile uint32_t g_last_ms = 0U;   /* ms timestamp of last char (SysTick) */
static volatile uint32_t g_ms_tick = 0U;   /* SysTick 1ms counter */

/* ============================================================
 * Low-level GPIO helpers
 * ============================================================ */
/** Configure GPIO mode: cfg is the 4-bit CNF+MODE value */
static void gpio_cfg(GPIO_TypeDef *gpio, uint8_t pin, uint8_t cfg)
{
    volatile uint32_t *cr = (pin < 8U) ? &gpio->CRL : &gpio->CRH;
    uint32_t shift = (uint32_t)(pin & 0x07U) * 4UL;
    *cr &= ~(0xFUL << shift);
    *cr |=  ((uint32_t)cfg << shift);
}

/** Write a pin level: level=1 -> set high (BSRR), level=0 -> set low (BRR) */
static void pin_write(GPIO_TypeDef *gpio, uint8_t pin, uint8_t level)
{
    if (level != 0U) {
        gpio->BSRR = (1UL << pin);
    } else {
        gpio->BRR  = (1UL << pin);
    }
}

/* ---------- RGB LED ---------- */
/** RGB LED on: all channels driven to their active level (white) */
static void rgb_led_on(void)
{
    pin_write(RGB_PORT, LED_R_PIN, RGB_ON_LEVEL);
    pin_write(RGB_PORT, LED_G_PIN, RGB_ON_LEVEL);
    pin_write(RGB_PORT, LED_B_PIN, RGB_ON_LEVEL);
}

/** RGB LED off */
static void rgb_led_off(void)
{
    pin_write(RGB_PORT, LED_R_PIN, 1U - RGB_ON_LEVEL);
    pin_write(RGB_PORT, LED_G_PIN, 1U - RGB_ON_LEVEL);
    pin_write(RGB_PORT, LED_B_PIN, 1U - RGB_ON_LEVEL);
}

/* ---------- Buzzer ---------- */
static void beep_on(void)
{
    pin_write(BEEP_PORT, BEEP_PIN, BEEP_ON_LEVEL);
}

static void beep_off(void)
{
    pin_write(BEEP_PORT, BEEP_PIN, 1U - BEEP_ON_LEVEL);
}

/* ============================================================
 * SysTick accurate 1ms time base (interrupt mode)
 * ============================================================ */
static void systick_init(void)
{
    uint32_t clk = SystemCoreClock;
    if (clk == 0U) {
        clk = 72000000UL;                     /* fallback 72MHz */
    }
    SysTick->LOAD = (clk / 1000UL) - 1UL;     /* CLKSOURCE=HCLK, 1ms = HCLK/1000 */
    SysTick->VAL  = 0UL;
    /* bit1=TICKINT, bit2=CLKSOURCE(HCLK), bit0=ENABLE */
    SysTick->CTRL = (1UL << 1) | (1UL << 2) | (1UL << 0);
}

/** SysTick ISR: increment every 1ms */
void SysTick_Handler(void)
{
    g_ms_tick++;
}

/* ============================================================
 * RGB LED / buzzer GPIO init
 * ============================================================ */
static void led_beep_init(void)
{
    RCC->APB2ENR |= (1UL << 3) | (1UL << 2);  /* GPIOBEN(bit3), GPIOAEN(bit2) */

    /* RGB: PB0/PB1/PB5; Buzzer: PA8. All push-pull 50MHz: MODE=11,CNF=00 -> 0x3 */
    gpio_cfg(RGB_PORT,  LED_R_PIN, 0x3U);
    gpio_cfg(RGB_PORT,  LED_G_PIN, 0x3U);
    gpio_cfg(RGB_PORT,  LED_B_PIN, 0x3U);
    gpio_cfg(BEEP_PORT, BEEP_PIN,  0x3U);   /* PA8 is in CRH; gpio_cfg handles it */

    rgb_led_off();                            /* all off at power-up */
    beep_off();
}

/* ============================================================
 * USART1 init
 * ============================================================ */
static void usart1_echo_init(void)
{
    uint32_t clk = SystemCoreClock;
    uint32_t baud = ECHO_BAUD;
    uint16_t brr;

    if (clk == 0U) {
        clk = 72000000UL;
    }
    baud = (baud > 0UL) ? baud : 115200UL;
    brr = (uint16_t)((clk + (baud >> 1U)) / baud);

    /* 1) clocks: AFIOEN(bit0), GPIOAEN(bit2), USART1EN(bit14) */
    RCC->APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 14);

    /* 2) GPIO: PA9(TX)=alt push-pull 50MHz(0xB), PA10(RX)=floating input(0x4) */
    gpio_cfg(GPIOA, ECHO_TX_PIN, 0xBU);
    gpio_cfg(GPIOA, ECHO_RX_PIN, 0x4U);

    /* 3) baud rate */
    USART1->BRR = (uint32_t)brr;

    /* 4) CR1: UE, TE, RE, RXNEIE (8 data bits, 1 stop, no parity) */
    USART1->CR1 = (1UL << 13) | (1UL << 3) | (1UL << 2) | (1UL << 5);

    /* 5) enable USART1 IRQ (IRQ37 -> ISER[1] bit5) */
    NVIC->ISER[ECHO_USART_IRQ_INDEX] |= (1UL << ECHO_USART_IRQ_BIT);
}

/* ============================================================
 * char based USART TX/RX
 * ============================================================ */
/** Blocking send one char: wait for TXE(bit7) then write DR */
static void usart1_send_char(char ch)
{
    while ((USART1->SR & (1UL << 7)) == 0UL) {
        /* wait for transmit data register empty */
    }
    USART1->DR = (uint32_t)(uint8_t)ch;
}

/** Blocking receive one char: wait for RXNE(bit5) then read DR (clears RXNE) */
static char usart1_recv_char(void)
{
    while ((USART1->SR & (1UL << 5)) == 0UL) {
        /* wait for received data */
    }
    return (char)(uint8_t)(USART1->DR & 0xFFUL);
}

/** Send a string */
static void usart1_send_str(const char *s)
{
    while (*s != '\0') {
        usart1_send_char(*s++);
    }
}

/** USART1 ISR: store command char and its precise timestamp.
 *  GPIO actions are NOT done here; the main loop runs them after idle timeout. */
void USART1_IRQHandler(void)
{
    char ch;

    if ((USART1->SR & (1UL << 5)) != 0UL) {
        ch = usart1_recv_char();   /* read DR, clears RXNE */
        g_last_ch = ch;            /* keep only the most recent char */
        g_last_ms = g_ms_tick;     /* timestamp from SysTick */
        g_has_new = 1U;            /* notify main loop */
    }
}

/* ============================================================
 * Command execution: '1'=LED on, '2'=buzzer on, '0'=all off
 * ============================================================ */
static void exec_command(char ch)
{
    switch (ch) {
        case '1':
            rgb_led_on();
            usart1_send_str("\r\n[OK] RGB LED ON\r\n");
            break;
        case '2':
            beep_on();
            usart1_send_str("\r\n[OK] BEEP ON\r\n");
            break;
        case '0':
            rgb_led_off();
            beep_off();
            usart1_send_str("\r\n[OK] ALL OFF\r\n");
            break;
        default:
            usart1_send_str("\r\n[?] Unknown cmd: ");
            usart1_send_char(ch);
            usart1_send_str(" (use 1/2/0)\r\n");
            break;
    }
}

/* ============================================================
 * main
 * ============================================================ */
int main(void)
{
    systick_init();                          /* start 1ms time base first */
    led_beep_init();
    usart1_echo_init();

    /* ---- power-on self test: LED + buzzer on for 300ms ---- */
    rgb_led_on();
    beep_on();
    {
        uint32_t t0 = g_ms_tick;
        while ((g_ms_tick - t0) < 300U) {
            /* wait 300ms (SysTick is running) */
        }
    }
    rgb_led_off();
    beep_off();
    /* ---- end of self test ---- */

    usart1_send_str("Ready. Cmd: '1'=RGB on, '2'=BEEP on, '0'=all off\r\n");

    for (;;) {
        if (g_has_new != 0U) {
            /* unsigned subtraction naturally handles counter wrap-around */
            if ((g_ms_tick - g_last_ms) >= CMD_IDLE_MS) {
                exec_command(g_last_ch);     /* idle 500ms elapsed, run command */
                g_has_new = 0U;
            }
        }
    }
}
