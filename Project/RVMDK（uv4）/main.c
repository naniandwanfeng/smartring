/**
 * @file    main.c
 * @brief   STM32F103VET6 + FreeRTOS 11.3.1
 *
 * Converted from the original bare-metal Demo_Code:
 *   - USART1 command: '1' = RGB LED on, '2' = buzzer on, '0' = all off
 *     (command is executed 500ms after the last character, same as before)
 *   - DHT11 on PE6 reports temperature/humidity to USART1 every 2 seconds
 *   - Power-on self test: LED + buzzer on for 300ms, then off
 *
 * FreeRTOS mapping:
 *   - USART1 ISR -> cmd_queue (xQueueSendFromISR)
 *   - Command task     : receives queue, drives LED/buzzer, prints ACK
 *   - DHT11 task       : reads sensor, prints report, vTaskDelay(2000ms)
 *   - SysTick is owned by the RTOS; vTaskDelay replaces polling delay_ms
 *   - DWT CYCCNT is still used for DHT11 microsecond-level bit banging
 */
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* ============================================================
 * Handles shared with the ISR / tasks
 * ============================================================ */
static QueueHandle_t      g_cmd_queue   = NULL;
static SemaphoreHandle_t  g_uart_mutex  = NULL;

/* ============================================================
 * Low-level GPIO helpers
 * ============================================================ */
static void gpio_cfg(GPIO_TypeDef *gpio, uint8_t pin, uint8_t cfg)
{
    volatile uint32_t *cr = (pin < 8U) ? &gpio->CRL : &gpio->CRH;
    uint32_t shift = (uint32_t)(pin & 0x07U) * 4UL;

    *cr &= ~(0xFUL << shift);
    *cr |=  ((uint32_t)cfg << shift);
}

static void pin_write(GPIO_TypeDef *gpio, uint8_t pin, uint8_t level)
{
    if (level != 0U) {
        gpio->BSRR = (1UL << pin);
    } else {
        gpio->BRR  = (1UL << pin);
    }
}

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

static void beep_on(void)
{
    pin_write(BEEP_PORT, BEEP_PIN, BEEP_ON_LEVEL);
}

static void beep_off(void)
{
    pin_write(BEEP_PORT, BEEP_PIN, 1U - BEEP_ON_LEVEL);
}

/* ============================================================
 * DWT cycle counter microsecond delay (does not use SysTick)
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
    uint32_t start;
    uint32_t ticks;

    if (clk == 0U) {
        clk = 72000000UL;
    }
    ticks = us * (clk / 1000000UL);
    start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < ticks) {
        /* busy wait */
    }
}

/* ============================================================
 * DHT11 driver (PE6)
 * ============================================================ */
/* DHT11 single-wire, push-pull + internal pull-up scheme:
 * - Drive the 20ms start pulse with push-pull output (0x3) so it is solid.
 * - Switch to input with internal pull-up (0x8, CNF=10 MODE=00 with ODR=1)
 *   for the response and 40 data bits. STM32F1 internal pull-up (~40k)
 *   keeps the idle bus high even when the board's external 4.7k resistor
 *   is not soldered. */
#define DHT_SET()    pin_write(DHT_PORT, DHT_PIN, 1U)   /* ODR=1: enable internal pull-up when input */
#define DHT_CLR()    pin_write(DHT_PORT, DHT_PIN, 0U)   /* ODR=0: drive low */
#define DHT_READ()   (((DHT_PORT->IDR >> DHT_PIN) & 1UL) != 0UL)
#define DHT_OUT()    gpio_cfg(DHT_PORT, DHT_PIN, 0x3U)  /* push-pull 50MHz: drive start pulse */
#define DHT_IN()     gpio_cfg(DHT_PORT, DHT_PIN, 0x8U)  /* input, pull-up/down selected by ODR */

typedef struct {
    uint8_t rh_int;
    uint8_t rh_dec;
    uint8_t t_int;
    uint8_t t_dec;
    uint8_t t_neg;
} DHT11_Data;

/* Diagnostics filled by dht_read(), printed by vDhtTask() on failure.
 * stage: 0 = no response (response-low timeout)
 *        1 = response high timeout
 *        2 = 5 bytes received (then checksum decides) */
static uint8_t g_dht_raw[5] = {0U, 0U, 0U, 0U, 0U};
static uint8_t g_dht_stage = 0U;
static uint8_t g_dht_idle = 0U;   /* PE6 level before start signal: 1 = pulled high OK, 0 = shorted/wiring issue */

static void dht_init(void)
{
    RCC->APB2ENR |= (1UL << DHT_APB2EN_BIT);
    DHT_SET();    /* ODR=1 first, so switching to input selects PULL-UP (not down) */
    DHT_IN();     /* input + internal pull-up: idle bus reads high */
}

static uint8_t dht_wait_level(uint8_t want, uint32_t timeout_us)
{
    while (DHT_READ() != want) {
        if (timeout_us == 0U) {
            return 1U;
        }
        delay_us(1U);
        timeout_us--;
    }
    return 0U;
}

static uint8_t dht_read_bit(void)
{
    if (dht_wait_level(0U, 200U)) {
        return 0U;
    }
    if (dht_wait_level(1U, 200U)) {
        return 0U;
    }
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

/* Return 0 = ok, 1 = no response, 2 = checksum error.
 * The 30us high pulse, response detection and 40 data bits are all
 * microsecond-timed. They run inside a critical section so SysTick (1kHz)
 * cannot fire in the middle: an interrupt there would stretch the 30us
 * pulse beyond 40us (sensor ignores it) or corrupt the bit sampling.
 * The 20ms start pulse stays outside the critical section because the DWT
 * counter keeps running across interrupts, so its width stays accurate. */
static uint8_t dht_read(DHT11_Data *d)
{
    uint8_t b[5];
    uint8_t i;

    /* Pin sits as input + internal pull-up at rest. Sample the idle level
     * first: it must read high. If low, the DATA line is shorted / sensor
     * unpowered / miswired - internal pull-up cannot overcome a hard short. */
    DHT_SET();                  /* ODR=1 -> internal pull-up */
    DHT_IN();
    delay_us(5U);
    g_dht_idle = DHT_READ() ? 1U : 0U;

    /* Drive the start pulse with push-pull output so it is a clean, solid
     * >18ms low, then release and switch back to input + internal pull-up. */
    DHT_OUT();
    DHT_CLR();                  /* master drives low */
    delay_us(20000UL);          /* start signal: >18ms low */

    taskENTER_CRITICAL();

    DHT_SET();                  /* ODR=1 before switching -> pull-up, not down */
    DHT_IN();                   /* release bus; internal pull-up brings it high */
    delay_us(30UL);

    if (dht_wait_level(0U, 200U)) {
        g_dht_stage = 0U;
        taskEXIT_CRITICAL();
        return 1U;
    }
    if (dht_wait_level(1U, 200U)) {
        g_dht_stage = 1U;
        taskEXIT_CRITICAL();
        return 1U;
    }

    for (i = 0U; i < 5U; i++) {
        b[i] = dht_read_byte();
        g_dht_raw[i] = b[i];
    }
    g_dht_stage = 2U;

    taskEXIT_CRITICAL();

    if ((uint8_t)(b[0] + b[1] + b[2] + b[3]) != b[4]) {
        return 2U;
    }

    d->rh_int = b[0];
    d->rh_dec = b[1];
    d->t_int  = b[2];
    d->t_dec  = b[3] & 0x7FU;
    d->t_neg  = (b[3] & 0x80U) ? 1U : 0U;
    return 0U;
}

/* ============================================================
 * USART1 init and byte output
 * ============================================================ */
static void usart1_init(void)
{
    uint32_t clk = SystemCoreClock;
    uint32_t baud = ECHO_BAUD;
    uint16_t brr;

    if (clk == 0U) {
        clk = 72000000UL;
    }
    baud = (baud > 0UL) ? baud : 115200UL;
    brr = (uint16_t)((clk + (baud >> 1U)) / baud);

    RCC->APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 14);

    gpio_cfg(GPIOA, ECHO_TX_PIN, 0xBU);   /* PA9  AF push-pull */
    gpio_cfg(GPIOA, ECHO_RX_PIN, 0x4U);   /* PA10 floating input */

    USART1->BRR = (uint32_t)brr;
    USART1->CR1 = (1UL << 13) | (1UL << 3) | (1UL << 2) | (1UL << 5);

    /* USART1 IRQ = 37. Priority 5 is at or below
     * configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, so the ISR may call
     * xQueueSendFromISR(). */
    NVIC_IP->IP[37U] = (uint8_t)(5U << 4);
    NVIC->ISER[ECHO_USART_IRQ_INDEX] |= (1UL << ECHO_USART_IRQ_BIT);
}

static void usart1_send_char(char ch)
{
    while ((USART1->SR & (1UL << 7)) == 0UL) {
        /* wait for TDRE */
    }
    USART1->DR = (uint32_t)(uint8_t)ch;
}

static void usart1_send_str(const char *s)
{
    while (*s != '\0') {
        usart1_send_char(*s++);
    }
}

static void usart1_send_u8(uint8_t v)
{
    if (v >= 100U) {
        v = 99U;
    }
    usart1_send_char((char)('0' + (v / 10U)));
    usart1_send_char((char)('0' + (v % 10U)));
}

/* Print a byte as two hex digits, for DHT11 raw-byte diagnostics. */
static void usart1_send_hex(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    usart1_send_char(hex[(v >> 4U) & 0x0FU]);
    usart1_send_char(hex[v & 0x0FU]);
}

/* Serialize all task-owned UART output so reports and ACKs never interleave. */
static void uart_lock(void)
{
    if (g_uart_mutex != NULL) {
        xSemaphoreTake(g_uart_mutex, portMAX_DELAY);
    }
}

static void uart_unlock(void)
{
    if (g_uart_mutex != NULL) {
        xSemaphoreGive(g_uart_mutex);
    }
}

/* ============================================================
 * GPIO / hardware init
 * ============================================================ */
static void hardware_init(void)
{
    RCC->APB2ENR |= (1UL << 3) | (1UL << 2);   /* GPIOB, GPIOA */

    gpio_cfg(RGB_PORT, LED_R_PIN, 0x3U);
    gpio_cfg(RGB_PORT, LED_G_PIN, 0x3U);
    gpio_cfg(RGB_PORT, LED_B_PIN, 0x3U);
    gpio_cfg(BEEP_PORT, BEEP_PIN,  0x3U);      /* PA8 uses CRH */

    rgb_led_off();
    beep_off();

    delay_us_init();
    dht_init();
    usart1_init();
}

/* ============================================================
 * USART1 ISR: only enqueue the character, never block here
 * ============================================================ */
void USART1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    char ch;

    if ((USART1->SR & (1UL << 5)) != 0UL) {
        ch = (char)(uint8_t)(USART1->DR & 0xFFUL);   /* read DR clears RXNE */
        xQueueSendFromISR(g_cmd_queue, &ch, &xHigherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ============================================================
 * Command task
 * ============================================================ */
static void exec_command(char ch)
{
    uart_lock();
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
    uart_unlock();
}

static void vCommandTask(void *pvParameters)
{
    char ch = 0U;

    (void)pvParameters;

    /* Power-on self test, non-blocking thanks to the RTOS tick. */
    rgb_led_on();
    beep_on();
    vTaskDelay(pdMS_TO_TICKS(300U));
    rgb_led_off();
    beep_off();

    vTaskDelay(pdMS_TO_TICKS(1000U));   /* let DHT11 settle */
    uart_lock();
    usart1_send_str("Ready. Cmd: '1'=RGB on, '2'=BEEP on, '0'=all off\r\n");
    usart1_send_str("DHT11 v4 pullup, report every 2s\r\n");
    uart_unlock();

    for (;;) {
        if (xQueueReceive(g_cmd_queue, &ch, portMAX_DELAY) == pdTRUE) {
            /* Match the original behaviour: wait until 500ms after the
             * last received char, then execute only the latest command. */
            for (;;) {
                if (xQueueReceive(g_cmd_queue, &ch,
                                  pdMS_TO_TICKS(CMD_IDLE_MS)) != pdTRUE) {
                    break;
                }
            }
            exec_command(ch);
        }
    }
}

/* ============================================================
 * DHT11 task
 * ============================================================ */
static void vDhtTask(void *pvParameters)
{
    DHT11_Data d;
    uint8_t r;

    (void)pvParameters;

    /* Give the command task time to finish its self test first. */
    vTaskDelay(pdMS_TO_TICKS(1300U));

    /* Bus self-test: sample PE6 idle level several times and report it.
     * Pin is input + internal pull-up, so a healthy idle bus reads 1.
     * Reading 0 means the line is shorted to ground / sensor unpowered /
     * DATA miswired - internal pull-up cannot overcome a hard short. */
    uart_lock();
    {
        uint8_t s;
        uint8_t high_cnt = 0U;
        DHT_SET();              /* ODR=1 -> internal pull-up */
        DHT_IN();
        for (s = 0U; s < 8U; s++) {
            delay_us(50U);
            if (DHT_READ()) {
                high_cnt++;
            }
        }
        usart1_send_str("DHT11 bus check PE6: high=");
        usart1_send_u8(high_cnt);
        usart1_send_str("/8 (expect 8)\r\n");
    }
    uart_unlock();

    for (;;) {
        r = dht_read(&d);

        uart_lock();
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
            usart1_send_str("DHT11: no response, idle=");
            usart1_send_u8(g_dht_idle);
            usart1_send_str(" stage=");
            usart1_send_u8(g_dht_stage);
            usart1_send_str(" raw=");
            usart1_send_hex(g_dht_raw[0]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[1]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[2]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[3]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[4]);
            usart1_send_str("\r\n");
        } else {
            usart1_send_str("DHT11: checksum error raw=");
            usart1_send_hex(g_dht_raw[0]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[1]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[2]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[3]);
            usart1_send_char(' ');
            usart1_send_hex(g_dht_raw[4]);
            usart1_send_str("\r\n");
        }
        uart_unlock();

        vTaskDelay(pdMS_TO_TICKS(DHT_REPORT_MS));
    }
}

/* ============================================================
 * FreeRTOS hook
 * ============================================================ */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {
        /* halt on stack overflow */
    }
}

/* ============================================================
 * main
 * ============================================================ */
int main(void)
{
    /* SystemInit() is already called by startup_stm32f10x_hd.s. */
    hardware_init();

    g_cmd_queue  = xQueueCreate(8U, sizeof(char));
    g_uart_mutex = xSemaphoreCreateMutex();

    if ((g_cmd_queue != NULL) && (g_uart_mutex != NULL)) {
        xTaskCreate(vCommandTask, "Cmd", 256, NULL, 3, NULL);
        xTaskCreate(vDhtTask,     "DHT", 256, NULL, 2, NULL);
        vTaskStartScheduler();
    }

    /* Scheduler failed to start (not enough heap). */
    for (;;) {
        /* wait */
    }
}
