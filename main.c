/**
 * @file    main.c
 * @brief   STM32F103VET6 USART1 command control + DHT11 monitor
 *
 * 1) SysTick 1ms interrupt time base (replaces the inaccurate polling delay).
 * 2) Serial command, executed after idle time CMD_IDLE_MS (500ms):
 *        '1' -> RGB LED on (all RGB = white)
 *        '2' -> buzzer on
 *        '0' -> RGB LED and buzzer both off
 * 3) DHT11 (PE6) temperature/humidity, printed to USART1 every 2 seconds.
 *
 * Hardware (edit section 2 of main.h if your wiring differs):
 *   USART1_TX=PA9, USART1_RX=PA10, 115200-8-N-1
 *   RGB LED: PB0(R)/PB1(G)/PB5(B), active low
 *   Buzzer : PA8, active high
 *   DHT11  : PE6 (VCC->3.3V, GND->GND, DATA->PE6, pull-up on data line)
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
static void rgb_led_on(void)
{
    pin_write(RGB_PORT, LED_R_PIN, RGB_ON_LEVEL);
    pin_write(RGB_PORT, LED_G_PIN, RGB_ON_LEVEL);
    pin_write(RGB_PORT, LED_B_PIN, RGB_ON_LEVEL);
}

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

/** Blocking delay in ms using SysTick counter */
static void delay_ms(uint32_t ms)
{
    uint32_t start = g_ms_tick;
    while ((g_ms_tick - start) < ms) {
        /* wait */
    }
}

/* ============================================================
 * DWT cycle counter: microsecond delay (independent of SysTick)
 * ============================================================ */
static void delay_us_init(void)
{
    DEMCR |= (1UL << 24);      /* TRCENA: enable DWT */
    DWT->CTRL = 0UL;
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= (1UL << 0);   /* CYCCNTENA */
}

static void delay_us(uint32_t us)
{
    uint32_t clk = SystemCoreClock;
    uint32_t start, ticks;
    if (clk == 0U) {
        clk = 72000000UL;
    }
    ticks = us * (clk / 1000000UL);
    start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < ticks) {
        /* wait */
    }
}

/* ============================================================
 * DHT11 driver (PE6), register level
 * ============================================================ */
#define DHT_SET()   pin_write(DHT_PORT, DHT_PIN, 1U)
#define DHT_CLR()   pin_write(DHT_PORT, DHT_PIN, 0U)
#define DHT_READ()  (((DHT_PORT->IDR >> DHT_PIN) & 1UL) != 0UL)
#define DHT_OUT()   gpio_cfg(DHT_PORT, DHT_PIN, 0x3U)  /* push-pull output 50MHz */
#define DHT_IN()    gpio_cfg(DHT_PORT, DHT_PIN, 0x8U)  /* input with pull-up */

typedef struct {
    uint8_t rh_int;   /* humidity integer  (%RH) */
    uint8_t rh_dec;   /* humidity decimal */
    uint8_t t_int;    /* temperature integer (degC) */
    uint8_t t_dec;    /* temperature decimal */
    uint8_t t_neg;    /* 0 = positive, 1 = negative */
} DHT11_Data;

static void dht_init(void)
{
    RCC->APB2ENR |= (1UL << DHT_APB2EN_BIT);  /* GPIOE clock */
    DHT_IN();
    DHT_SET();                                /* idle high */
}

/** Wait until the data line reaches 'want' level, with microsecond timeout.
 *  Return 0 = ok, 1 = timeout. */
static uint8_t dht_wait_level(uint8_t want, uint32_t timeout_us)
{
    while (DHT_READ() != want) {
        if (timeout_us == 0U) return 1;
        delay_us(1);
        timeout_us--;
    }
    return 0;
}

/** Read one bit. DHT11 bit: 54us low start, then 26-28us high = 0, 70us high = 1.
 *  Sample 40us after the line goes high. */
static uint8_t dht_read_bit(void)
{
    if (dht_wait_level(0U, 200U)) return 0;   /* wait for low pulse */
    if (dht_wait_level(1U, 200U)) return 0;   /* wait for high */
    delay_us(40U);
    return DHT_READ() ? 1U : 0U;
}

static uint8_t dht_read_byte(void)
{
    uint8_t b = 0U;
    uint8_t i;
    for (i = 0U; i < 8U; i++) {
        b <<= 1;
        b |= dht_read_bit();
    }
    return b;
}

/** Read DHT11. Return 0 = ok, 1 = no response, 2 = checksum error. */
static uint8_t dht_read(DHT11_Data *d)
{
    uint8_t b[5];
    uint8_t i;

    /* start signal: master pulls low >=18ms, then high 20-40us */
    DHT_OUT();
    DHT_CLR();
    delay_ms(20U);
    DHT_SET();
    delay_us(30U);
    DHT_IN();

    /* DHT11 response: 83us low + 87us high */
    if (dht_wait_level(0U, 200U)) return 1U;
    if (dht_wait_level(1U, 200U)) return 1U;

    /* 40 data bits = 5 bytes */
    for (i = 0U; i < 5U; i++) {
        b[i] = dht_read_byte();
    }

    if ((uint8_t)(b[0] + b[1] + b[2] + b[3]) != b[4]) return 2U;

    d->rh_int = b[0];
    d->rh_dec = b[1];
    d->t_int  = b[2];
    d->t_dec  = b[3] & 0x7FU;
    d->t_neg  = (b[3] & 0x80U) ? 1U : 0U;
    return 0U;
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
static void usart1_send_char(char ch)
{
    while ((USART1->SR & (1UL << 7)) == 0UL) {
        /* wait for transmit data register empty */
    }
    USART1->DR = (uint32_t)(uint8_t)ch;
}

static char usart1_recv_char(void)
{
    while ((USART1->SR & (1UL << 5)) == 0UL) {
        /* wait for received data */
    }
    return (char)(uint8_t)(USART1->DR & 0xFFUL);
}

static void usart1_send_str(const char *s)
{
    while (*s != '\0') {
        usart1_send_char(*s++);
    }
}

/** Send an unsigned byte as two decimal digits (0..99) */
static void usart1_send_u8(uint8_t v)
{
    if (v >= 100U) v = 99U;
    usart1_send_char((char)('0' + (v / 10U)));
    usart1_send_char((char)('0' + (v % 10U)));
}

/** USART1 ISR: store command char and its precise timestamp. */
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
 * DHT11 report to USART1
 * ============================================================ */
static void dht_report(void)
{
    DHT11_Data d;
    uint8_t r = dht_read(&d);

    if (r == 0U) {
        usart1_send_str("DHT11: RH=");
        usart1_send_u8(d.rh_int);
        usart1_send_char('.');
        usart1_send_u8(d.rh_dec);
        usart1_send_str("%  TEMP=");
        usart1_send_char(d.t_neg ? '-' : '+');
        usart1_send_u8(d.t_int);
        usart1_send_char('.');
        usart1_send_u8(d.t_dec);
        usart1_send_str("C\r\n");
    } else if (r == 1U) {
        usart1_send_str("DHT11: no response (check PE6 wiring)\r\n");
    } else {
        usart1_send_str("DHT11: checksum error\r\n");
    }
}

/* ============================================================
 * main
 * ============================================================ */
int main(void)
{
    uint32_t last_dht_ms = 0U;

    systick_init();                          /* start 1ms time base first */
    delay_us_init();                         /* DWT cycle counter for us delay */
    led_beep_init();
    usart1_echo_init();
    dht_init();

    /* ---- power-on self test: LED + buzzer on for 300ms ---- */
    rgb_led_on();
    beep_on();
    delay_ms(300U);
    rgb_led_off();
    beep_off();
    /* ---- end of self test ---- */

    delay_ms(1000U);                         /* let DHT11 settle after power-up */
    usart1_send_str("Ready. Cmd: '1'=RGB on, '2'=BEEP on, '0'=all off\r\n");
    usart1_send_str("DHT11 on PE6, report every 2s\r\n");

    for (;;) {
        if (g_has_new != 0U) {
            /* unsigned subtraction naturally handles counter wrap-around */
            if ((g_ms_tick - g_last_ms) >= CMD_IDLE_MS) {
                exec_command(g_last_ch);     /* idle 500ms elapsed, run command */
                g_has_new = 0U;
            }
        }

        /* DHT11 periodic report */
        if ((g_ms_tick - last_dht_ms) >= DHT_REPORT_MS) {
            last_dht_ms = g_ms_tick;
            dht_report();
        }
    }
}
