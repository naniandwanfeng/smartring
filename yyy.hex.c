/**
 * @file    dht11_usart.c
 * @brief   野火指南者(STM32F103VET6) DHT11 温湿度采集 -> 串口助手显示
 *
 * 功能：
 *   - DHT11 数据线接 PE6（指南者 "DHT11/DS18B20接口" U16 的 DATA 脚）
 *   - 使用 SysTick 作微秒时基，严格遵循 DHT11 单总线时序
 *   - 每 2 秒通过 USART1(PA9-TX / PA10-RX, 115200-8-N-1) 输出一次温湿度
 *   - 带 40bit 数据校验、响应超时判断、负温度符号处理
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *   DHT11 VCC  -> 3V3
 *   DHT11 GND  -> GND
 *   DHT11 DATA -> PE6 （板载 4K7 上拉到 3V3，故 MCU 用开漏输出即可）
 *   USB 线接板上的 USB-MINI(USB转串口 CH340G)，电脑端打开串口助手：
 *   波特率 115200、数据位 8、停止位 1、无校验、无流控。
 *
 * 注意：
 *   1) 原理图上 DHT11/DS18B20 接口默认不焊接，需外接 DHT11 模块/传感器。
 *   2) DHT11 两次读取间隔至少 2s，本程序按 2s 周期读取。
 *   3) 本文件完全自包含，不依赖 main.h / 标准库 / printf。
 *      编译工程时请只保留本文件里的 main()，旧的 main.c 从工程中移除
 *      （或排除编译），否则会出现 main 重复定义。
 *   4) 本工程 C 标准为 C90（Keil 选项 uC99=0），因此所有变量声明
 *      必须放在函数/块开头，不可写在 for 循环体内或语句之后。
 *
 * 串口输出示例：
 *   === DHT11 on PE6 | USART1 115200 ===
 *   DHT11  Temp: 26.0 C   Humi: 45.0 %RH   [OK]
 */

#include <stdint.h>

/* ============================================================
 * 1. 寄存器定义（STM32F103xE，全部加 D_ 前缀避免与 main.h 冲突）
 * ============================================================ */
#define D_PERIPH_BASE       0x40000000UL
#define D_APB2PERIPH_BASE   (D_PERIPH_BASE  + 0x00010000UL)
#define D_AHBPERIPH_BASE    (D_PERIPH_BASE  + 0x00020000UL)

#define D_RCC_BASE          (D_AHBPERIPH_BASE   + 0x00001000UL) /* 0x40021000 */
#define D_GPIOA_BASE        (D_APB2PERIPH_BASE  + 0x00000800UL) /* 0x40010800 */
#define D_GPIOE_BASE        (D_APB2PERIPH_BASE  + 0x00001800UL) /* 0x40011800 */
#define D_USART1_BASE       (D_APB2PERIPH_BASE  + 0x00003800UL) /* 0x40013800 */
#define D_SYSTICK_BASE      0xE000E010UL

typedef struct {
    volatile uint32_t CR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t APB2RSTR;
    volatile uint32_t APB1RSTR;
    volatile uint32_t AHBENR;
    volatile uint32_t APB2ENR;
    volatile uint32_t APB1ENR;
    volatile uint32_t BDCR;
    volatile uint32_t CSR;
} D_RCC_TypeDef;
#define D_RCC  ((D_RCC_TypeDef *)D_RCC_BASE)

typedef struct {
    volatile uint32_t CRL;   /* pin 0~7  */
    volatile uint32_t CRH;   /* pin 8~15 */
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
    volatile uint32_t LCKR;
} D_GPIO_TypeDef;
#define D_GPIOA  ((D_GPIO_TypeDef *)D_GPIOA_BASE)
#define D_GPIOE  ((D_GPIO_TypeDef *)D_GPIOE_BASE)

typedef struct {
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t BRR;
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t CR3;
    volatile uint32_t GTPR;
} D_USART_TypeDef;
#define D_USART1  ((D_USART_TypeDef *)D_USART1_BASE)

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t LOAD;
    volatile uint32_t VAL;
    volatile uint32_t CALIB;
} D_SysTick_TypeDef;
#define D_SYSTICK  ((D_SysTick_TypeDef *)D_SYSTICK_BASE)

/* 系统时钟由 system_stm32f10x.c 提供（本工程 SYSCLK_FREQ_72MHz = 72MHz） */
extern uint32_t SystemCoreClock;

/* ============================================================
 * 2. 用户配置
 * ============================================================ */
#define DHT_BAUD            115200UL
#define DHT_TX_PIN          9U      /* PA9  = USART1_TX */
#define DHT_PORT            D_GPIOE
#define DHT_PIN             6U      /* PE6  = DHT11 DATA */

/* RCC_APB2ENR 位 */
#define D_RCC_AFIOEN        (1UL << 0)
#define D_RCC_IOPAEN        (1UL << 2)
#define D_RCC_IOPEEN        (1UL << 6)
#define D_RCC_USART1EN      (1UL << 14)

/* GPIO CR 模式：CNF(bit3:2) | MODE(bit1:0) */
#define D_GPIO_OUT_OD_50M   0x7U    /* 开漏输出 50MHz —— DHT11 单总线 */

/* USART 标志位 */
#define D_USART_SR_TXE      (1UL << 7)  /* 发送寄存器空 */

/* DHT11 读取返回码 */
#define DHT_OK              0U
#define DHT_ERR_NO_LOW      1U      /* 等不到应答低电平 */
#define DHT_ERR_NO_HIGH     2U      /* 等不到应答高电平 */
#define DHT_ERR_NO_START    3U      /* 等不到数据位起始低电平 */
#define DHT_ERR_BIT_TIMEOUT 4U      /* 数据位超时 */
#define DHT_ERR_CHECKSUM    5U      /* 校验和错误 */

/* ============================================================
 * 3. 内部变量
 * ============================================================ */
static uint32_t g_ticks_per_us = 72UL;   /* SystemCoreClock/1MHz */

/* ============================================================
 * 4. 基础 GPIO / 延时
 * ============================================================ */
static void gpio_cfg(D_GPIO_TypeDef *gpio, uint8_t pin, uint8_t cfg)
{
    volatile uint32_t *cr = (pin < 8U) ? &gpio->CRL : &gpio->CRH;
    uint32_t shift = (uint32_t)(pin & 0x07U) * 4UL;
    *cr &= ~(0xFUL << shift);
    *cr |=  ((uint32_t)cfg << shift);
}

/** SysTick 作 24 位自由运行递减计数器（HCLK，不开中断） */
static void systick_us_init(void)
{
    if (SystemCoreClock != 0UL) {
        g_ticks_per_us = SystemCoreClock / 1000000UL;
        if (g_ticks_per_us == 0UL) {
            g_ticks_per_us = 1UL;
        }
    }
    D_SYSTICK->LOAD = 0x00FFFFFFUL;
    D_SYSTICK->VAL  = 0UL;
    /* bit0 ENABLE + bit2 CLKSOURCE(HCLK)，bit1 TICKINT 保持 0 */
    D_SYSTICK->CTRL = 0x00000005UL;
}

/** 微秒级阻塞延时（基于 SysTick 自由计数器，含 24 位回绕处理） */
static void delay_us(uint32_t us)
{
    uint32_t start = D_SYSTICK->VAL;
    uint32_t need  = us * g_ticks_per_us;
    uint32_t elapsed;
    do {
        elapsed = (start - D_SYSTICK->VAL) & 0x00FFFFFFUL;
    } while (elapsed < need);
}

static void delay_ms(uint32_t ms)
{
    while (ms-- != 0UL) {
        delay_us(1000UL);
    }
}

/* ============================================================
 * 5. DHT11 单总线驱动（PE6，开漏输出）
 * ============================================================ */
static void dht_init(void)
{
    D_RCC->APB2ENR |= D_RCC_IOPEEN;
    /* PE6 开漏输出 50MHz；ODR 置 1 -> 释放总线，靠外部 4K7 上拉为高 */
    gpio_cfg(DHT_PORT, DHT_PIN, D_GPIO_OUT_OD_50M);
    DHT_PORT->BSRR = (1UL << DHT_PIN);
}

static void dht_out_low(void)
{
    DHT_PORT->BRR = (1UL << DHT_PIN);
}

static void dht_release(void)
{
    DHT_PORT->BSRR = (1UL << DHT_PIN);
}

static uint8_t dht_read(void)
{
    return (uint8_t)((DHT_PORT->IDR >> DHT_PIN) & 1UL);
}

/** 等待总线变为指定电平，返回 0=成功，1=超时 */
static uint8_t dht_wait_level(uint8_t level, uint16_t tries)
{
    while (dht_read() != level) {
        if (tries-- == 0U) {
            return 1U;
        }
        delay_us(1UL);
    }
    return 0U;
}

/**
 * 读取 DHT11 一次完整数据（40bit）
 * buf[0] 湿度整数, buf[1] 湿度小数, buf[2] 温度整数,
 * buf[3] 温度小数(bit7=符号), buf[4] 校验字节
 */
static uint8_t dht11_read(uint8_t *buf)
{
    uint8_t i, j;
    uint8_t byte;    /* 当前接收字节（C90：声明须在块开头） */
    uint8_t bit;     /* 当前数据位 0/1 */

    /* 起始信号：主机拉低 20ms（手册要求 18~30ms），然后释放 */
    dht_out_low();
    delay_ms(20UL);
    dht_release();
    delay_us(30UL);

    /* 应答：传感器拉低约 83us，再拉高约 87us */
    if (dht_wait_level(0U, 200U) != 0U) {
        return DHT_ERR_NO_LOW;
    }
    if (dht_wait_level(1U, 200U) != 0U) {
        return DHT_ERR_NO_HIGH;
    }
    /* 应答高结束后进入第一个数据位的低电平 */
    if (dht_wait_level(0U, 200U) != 0U) {
        return DHT_ERR_NO_START;
    }

    /* 40bit，高位先送；每位 = 54us 低 + (24us=0 / 71us=1) 高 */
    for (i = 0U; i < 5U; i++) {
        byte = 0U;
        for (j = 0U; j < 8U; j++) {
            if (dht_wait_level(1U, 200U) != 0U) {
                return DHT_ERR_BIT_TIMEOUT;
            }
            /* 高电平持续 24us(0) 或 71us(1)，延迟 40us 后采样：
             * 40us 时 '0' 已变低、'1' 仍为高，故可直接读电平判定位值。 */
            delay_us(40UL);
            bit = dht_read();
            byte = (uint8_t)((byte << 1) | (bit & 1U));

            /* 关键：等待本数据位高电平结束（下降沿），再进入下一位。
             * 若省略，遇到连续的 '1' 时下一轮"等变高"会立即返回，
             * 导致后续数据位全部错位。 */
            if (dht_wait_level(0U, 200U) != 0U) {
                return DHT_ERR_BIT_TIMEOUT;
            }
        }
        buf[i] = byte;
    }

    /* 校验：低 4 字节之和 = 校验字节 */
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4]) {
        return DHT_ERR_CHECKSUM;
    }
    return DHT_OK;
}

/* ============================================================
 * 6. USART1 输出（PA9-TX，115200-8-N-1）
 * ============================================================ */
static void usart1_init(void)
{
    uint32_t clk = SystemCoreClock;
    uint16_t brr;

    if (clk == 0UL) {
        clk = 72000000UL;
    }
    brr = (uint16_t)((clk + (DHT_BAUD >> 1U)) / DHT_BAUD);

    D_RCC->APB2ENR |= D_RCC_AFIOEN | D_RCC_IOPAEN | D_RCC_USART1EN;
    /* PA9 = 复用推挽输出 50MHz (CNF=10,MODE=11 -> 0xB) */
    gpio_cfg(D_GPIOA, DHT_TX_PIN, 0xBU);

    D_USART1->BRR = (uint32_t)brr;
    /* UE(bit13) + TE(bit3)，8 位字长/1 停止位/无校验（CR1/CR2 其余位为 0） */
    D_USART1->CR1 = (1UL << 13) | (1UL << 3);
}

static void usart1_putc(char ch)
{
    while ((D_USART1->SR & D_USART_SR_TXE) == 0UL) {
    }
    D_USART1->DR = (uint32_t)(uint8_t)ch;
}

static void usart1_puts(const char *s)
{
    while (*s != '\0') {
        usart1_putc(*s++);
    }
}

/** 无符号整数转十进制输出（不依赖 printf） */
static void usart1_put_u32(uint32_t v)
{
    char buf[11];
    uint8_t n = 0U;

    if (v == 0UL) {
        usart1_putc('0');
        return;
    }
    while (v != 0UL) {
        buf[n++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }
    while (n != 0U) {
        usart1_putc(buf[--n]);
    }
}

static void print_result(const uint8_t *buf)
{
    uint8_t temp_dec = buf[3] & 0x7FU;
    uint8_t negative  = (buf[3] & 0x80U) ? 1U : 0U;

    usart1_puts("DHT11  Temp: ");
    if (negative != 0U) {
        usart1_putc('-');
    }
    usart1_put_u32(buf[2]);
    usart1_putc('.');
    usart1_put_u32(temp_dec);
    usart1_puts(" C   Humi: ");
    usart1_put_u32(buf[0]);
    usart1_putc('.');
    usart1_put_u32(buf[1]);
    usart1_puts(" %RH   [OK]\r\n");
}

static void print_error(uint8_t code)
{
    usart1_puts("DHT11 read error code: ");
    usart1_put_u32(code);
    usart1_puts("\r\n");
    /* 1=无应答低 2=无应答高 3=无数据起始 4=位超时 5=校验失败 */
}

/* ============================================================
 * 7. 主函数
 * ============================================================ */
int main(void)
{
    uint8_t buf[5];
    uint8_t err;     /* C90：声明须在函数开头 */

    systick_us_init();
    dht_init();
    usart1_init();

    usart1_puts("\r\n=== DHT11 on PE6 | USART1 115200 ===\r\n");

    /* 手册要求上电后至少等待 2s 再读取，避免传感器未稳定 */
    delay_ms(2000UL);

    for (;;) {
        err = dht11_read(buf);
        if (err == DHT_OK) {
            print_result(buf);
        } else {
            print_error(err);
        }
        /* 两次读取间隔至少 2s */
        delay_ms(2000UL);
    }
}
