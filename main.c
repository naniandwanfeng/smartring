/**
 * @file    main.c
 * @brief   STM32F103VET6（野火指南者）USART1 串口"只回显最后一个字符"（char 型）
 *
 * 功能：PC 串口助手点"手动发送"发一串字符（如 HELLO），单片机只回显最后一个字符（O）。
 *       实现：中断里每收到 1 个字符就覆盖保存为"最后字符"并清零空闲计时；
 *             停止发送超过 ECHO_IDLE_MS 后，主循环才把最后那个字符回发一次。
 *       USART1_TX=PA9, USART1_RX=PA10, 波特率 115200（见 main.h）。
 *
 * 说明：串口是字节流，手动发送不带结束符，故用"空闲超时"判定一串结束，
 *       串口助手无需勾选"发送新行"。点一次"发送"后停顿约 50ms 即回显末字符。
 *
 * 用法：Keil 新建 STM32F103VET6 工程，把 main.c + main.h 加入，
 *       使用 IDE 自带启动文件即可，无需标准库/HAL。
 */
#include "main.h"

/* ============================================================
 * 全局状态（中断与主循环共享，volatile 防止被编译器优化掉）
 * ============================================================ */
static volatile char     g_last_ch = 0U;   /* 最近收到的一个字符（不断被覆盖） */
static volatile uint8_t  g_has_new = 0U;   /* 1=收到过新字符，等待超时回显 */
static volatile uint32_t g_idle_ms = 0U;   /* 距最后一个字符的空闲毫秒数 */

/* ============================================================
 * 底层 GPIO
 * ============================================================ */
/** 配置 GPIO 模式：cfg 为 CNF+MODE 的 4 位组合值 */
static void gpio_cfg(GPIO_TypeDef *gpio, uint8_t pin, uint8_t cfg)
{
    volatile uint32_t *cr = (pin < 8U) ? &gpio->CRL : &gpio->CRH;
    uint32_t shift = (uint32_t)(pin & 0x07U) * 4UL;
    *cr &= ~(0xFUL << shift);
    *cr |=  ((uint32_t)cfg << shift);
}

/* ============================================================
 * 毫秒延时（SysTick 查询 COUNTFLAG，不占用中断）
 * ============================================================ */
static void delay_ms(uint32_t ms)
{
    uint32_t clk = SystemCoreClock;
    if (clk == 0U) {
        clk = 72000000UL;                     /* 取不到系统时钟按 72MHz 兜底 */
    }
    /* CLKSOURCE=HCLK，故 1ms = HCLK/1000 个周期 */
    SysTick->LOAD = (clk / 1000UL) - 1UL;
    SysTick->VAL  = 0UL;
    SysTick->CTRL = 0x00000005UL;              /* 使能 + HCLK + 不产生中断 */
    while (ms--) {
        while ((SysTick->CTRL & (1UL << 16)) == 0UL) {
            /* 等待本次 1ms 到时（读 CTRL 自动清 COUNTFLAG） */
        }
    }
    SysTick->CTRL = 0UL;                       /* 关闭 SysTick */
}

/* ============================================================
 * USART1 初始化
 * ============================================================ */
static void usart1_echo_init(void)
{
    uint32_t clk = SystemCoreClock;
    uint32_t baud = ECHO_BAUD;
    uint16_t brr;

    if (clk == 0U) {
        clk = 72000000UL;                     /* 取不到系统时钟按 72MHz 兜底 */
    }
    /* USART1 挂 APB2：系统 72MHz 时 APB2=72MHz（不分频），故 fCK=72MHz */
    baud = (baud > 0UL) ? baud : 115200UL;
    brr = (uint16_t)((clk + (baud >> 1U)) / baud);   /* 四舍五入的 USARTDIV */

    /* 1) 开时钟：AFIOEN(bit0)、GPIOAEN(bit2)、USART1EN(bit14) */
    RCC->APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 14);

    /* 2) GPIO：PA9(TX)=复用推挽 50MHz(CNF=10,MODE=11 -> 0xB)
     *          PA10(RX)=浮空输入(CNF=01,MODE=00 -> 0x4) */
    gpio_cfg(GPIOA, ECHO_TX_PIN, 0xBU);
    gpio_cfg(GPIOA, ECHO_RX_PIN, 0x4U);

    /* 3) 波特率 */
    USART1->BRR = (uint32_t)brr;

    /* 4) CR1：UE(bit13)=使能, TE(bit3)=发送使能, RE(bit2)=接收使能,
     *         RXNEIE(bit5)=接收中断使能。8 位字长、1 停止位、无校验。 */
    USART1->CR1 = (1UL << 13) | (1UL << 3) | (1UL << 2) | (1UL << 5);

    /* 5) NVIC 使能 USART1 中断（IRQ37 -> ISER[1] bit5） */
    NVIC->ISER[ECHO_USART_IRQ_INDEX] |= (1UL << ECHO_USART_IRQ_BIT);
}

/* ============================================================
 * char 型串口收发
 * ============================================================ */
/** 阻塞发送 1 个 char：等待 TXE(bit7) 置位后写 DR。
 *  char 先转 uint8_t 再写 DR，避免有符号 char 的符号扩展影响高 24 位。 */
static void usart1_send_char(char ch)
{
    while ((USART1->SR & (1UL << 7)) == 0UL) {
        /* 等待发送数据寄存器空 */
    }
    USART1->DR = (uint32_t)(uint8_t)ch;
}

/** 阻塞接收 1 个 char：等待 RXNE(bit5) 置位后读 DR（读 DR 同时清 RXNE） */
static char usart1_recv_char(void)
{
    while ((USART1->SR & (1UL << 5)) == 0UL) {
        /* 等待收到数据 */
    }
    return (char)(uint8_t)(USART1->DR & 0xFFUL);
}

/** USART1 中断服务函数：收到字符 -> 覆盖保存为"最后字符"，重置空闲计时。
 *  注意：中断里不回显，等主循环判定一串结束后只回显最后一个字符。 */
void USART1_IRQHandler(void)
{
    char ch;

    /* RXNE(bit5)=1 表示 DR 收到新数据 */
    if ((USART1->SR & (1UL << 5)) != 0UL) {
        ch = usart1_recv_char();   /* 读回一个 char（同时清 RXNE） */
        g_last_ch = ch;            /* 覆盖：只保留最近收到的这一个 */
        g_idle_ms = 0U;            /* 重新计空闲时间 */
        g_has_new = 1U;            /* 通知主循环有新字符待回显 */
    }
}

/* ============================================================
 * 主函数
 * ============================================================ */
int main(void)
{
    usart1_echo_init();

    /* 上电发一串提示，便于确认串口已工作（不需要可删） */
    {
        const char *s = "USART1 Last-Char Echo Ready\r\n";
        while (*s != '\0') {
            usart1_send_char(*s++);
        }
    }

    for (;;) {
        delay_ms(1U);                        /* 1ms 时基 */
        if (g_has_new != 0U) {
            if (g_idle_ms < ECHO_IDLE_MS) {
                g_idle_ms++;                 /* 空闲未到阈值，继续等新字符 */
            } else {
                /* 一串已结束：只回显最后收到的那一个字符 */
                usart1_send_char(g_last_ch);
                g_has_new = 0U;
            }
        }
    }
}
