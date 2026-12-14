/**
 * @file    main.c
 * @brief   STM32F103VET6 综合程序：USART1 轮询回响 + 命令控灯/蜂鸣器 + 按键中断
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    纯寄存器操作，不依赖标准外设库
 *
 * 【本次修改】
 *   1. 串口接收改为主循环轮询（不再依赖 USART1 中断，避免中断没进来导致无回显）。
 *   2. 上电自检：白灯闪 300ms + 蜂鸣器响 300ms，用来确认烧录的是新版程序。
 *   3. 收到命令后回显字符并回一条提示，方便确认命令确实被执行。
 *
 * 硬件（野火指南者）：
 *   USART1 TX/RX : PA9 / PA10，115200-8N1，接板载 CH340G
 *   KEY1 / EXTI0 : PA0   按下切换 RGB 七色循环开 / 关
 *   KEY2 / EXTI13: PC13  按下切换蜂鸣器响 / 停
 *   RGB LED      : PB0 / PB1 / PB5（共阳，低电平点亮）
 *   蜂鸣器       : PA8（高电平响）
 */

/* STM32F103VET6 属于大容量(HD)产品；若 Keil 工程已定义则不会重复定义 */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= 用户配置 ================= */

#define USART1_BAUD         115200u
#define KEY_DEBOUNCE_MS     5u                  /* 按键消抖(ms) */
#define LED_DELAY_MS        500u                /* 每种颜色停留时间(ms) */

#define LED_ON_LEVEL        0u                  /* 0=低电平点亮(共阳) */
#define BEEP_ON_LEVEL       1u                  /* 1=高电平响 */

#define NVIC_ENABLE_IRQ(IRQn) \
    (NVIC->ISER[(uint32_t)(IRQn) >> 5] |= (1u << ((uint32_t)(IRQn) & 0x1Fu)))

/* ================= 引脚定义 ================= */

#define KEY1_MASK           (1u << 0)           /* PA0 -> EXTI0 */
#define KEY2_MASK           (1u << 13)          /* PC13 -> EXTI13 */

#define LED_R_MASK          (1u << 0)           /* PB0 */
#define LED_G_MASK          (1u << 1)           /* PB1 */
#define LED_B_MASK          (1u << 5)           /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

#define BEEP_PIN_MASK       (1u << 8)           /* PA8 */

/* 七色编码：bit2=R, bit1=G, bit0=B */
static const uint8_t SevenColorBits[7] =
{
    0x04,   /* 红   R       */
    0x02,   /* 绿     G     */
    0x01,   /* 蓝       B   */
    0x06,   /* 黄   R+G     */
    0x03,   /* 青     G+B   */
    0x05,   /* 品红 R+  B   */
    0x07    /* 白   R+G+B   */
};

/* ================= 全局状态 ================= */

static volatile uint32_t g_u32Tick        = 0u;
static volatile uint32_t g_ledKeyLastMs   = 0u;
static volatile uint32_t g_beepKeyLastMs  = 0u;
static volatile uint8_t  s_beepOn         = 0u;
static volatile uint8_t  s_ledCycleOn     = 0u;
static volatile uint8_t  s_ledIndex       = 0u;
static volatile uint32_t s_ledNextMs      = 0u;

/* 中断中使用的函数提前声明 */
static void LED_Cycle_Set(uint8_t u8On);
static void BEEP_SetOn(uint8_t u8On);

/* ================= 基础时基 ================= */

static uint32_t Millis(void)
{
    return g_u32Tick;
}

void SysTick_Handler(void)
{
    g_u32Tick++;
}

static void Delay_ms(uint32_t u32Ms)
{
    uint32_t u32Start = g_u32Tick;
    while ((g_u32Tick - u32Start) < u32Ms)
    {
    }
}

/* ================= 串口阻塞发送 ================= */

static void USART1_SendByte(uint8_t u8Data)
{
    while ((USART1->SR & USART_SR_TXE) == 0u)
    {
    }
    USART1->DR = u8Data;
}

static void USART1_SendString(const char *pStr)
{
    while (*pStr != '\0')
    {
        USART1_SendByte((uint8_t)(*pStr));
        pStr++;
    }
}

/* ================= 串口命令解析 ================= */

/**
 * @brief  解析收到的字符/数值并执行动作，同时回一条提示
 */
static void USART1_Command(uint8_t u8Data)
{
    uint8_t cmd = u8Data;

    if ((u8Data >= (uint8_t)'0') && (u8Data <= (uint8_t)'9'))
    {
        cmd = (uint8_t)(u8Data - (uint8_t)'0');
    }

    switch (cmd)
    {
        case 1u:
            LED_Cycle_Set(1u);
            USART1_SendString("\r\n[OK] LED cycle ON\r\n");
            break;

        case 2u:
            LED_Cycle_Set(0u);
            USART1_SendString("\r\n[OK] LED OFF\r\n");
            break;

        case 3u:
            s_beepOn = 1u;
            BEEP_SetOn(s_beepOn);
            USART1_SendString("\r\n[OK] BEEP ON\r\n");
            break;

        case 4u:
            s_beepOn = 0u;
            BEEP_SetOn(s_beepOn);
            USART1_SendString("\r\n[OK] BEEP OFF\r\n");
            break;

        case 0u:
            LED_Cycle_Set(0u);
            s_beepOn = 0u;
            BEEP_SetOn(s_beepOn);
            USART1_SendString("\r\n[OK] ALL OFF\r\n");
            break;

        default:
            USART1_SendString("\r\n[?] unknown cmd\r\n");
            break;
    }
}

/**
 * @brief  串口轮询：收到一个字节就解析并原样回显
 */
static void USART1_Poll(void)
{
    uint8_t u8Data;

    if ((USART1->SR & USART_SR_RXNE) != 0u)
    {
        u8Data = (uint8_t)(USART1->DR & 0xFFu);  /* 读 DR 清 RXNE/ORE */
        USART1_SendByte(u8Data);                 /* 先原样回显 */
        USART1_Command(u8Data);                  /* 再执行命令 */
    }
}

/* ================= 按键中断服务函数 ================= */

void EXTI0_IRQHandler(void)
{
    uint32_t now;

    if ((EXTI->PR & (1u << 0)) != 0u)
    {
        EXTI->PR = (1u << 0);
        now = Millis();

        if ((now - g_ledKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_ledKeyLastMs = now;
            LED_Cycle_Set(s_ledCycleOn == 0u ? 1u : 0u);
        }
    }
}

void EXTI15_10_IRQHandler(void)
{
    uint32_t now;

    if ((EXTI->PR & (1u << 13)) != 0u)
    {
        EXTI->PR = (1u << 13);
        now = Millis();

        if ((now - g_beepKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_beepKeyLastMs = now;
            s_beepOn = (s_beepOn == 0u) ? 1u : 0u;
            BEEP_SetOn(s_beepOn);
        }
    }
}

/* ================= LED / 蜂鸣器输出 ================= */

static void LED_SetOne(uint32_t u32PinMask, uint8_t u8On)
{
    if (u8On)
    {
#if (LED_ON_LEVEL == 1u)
        GPIOB->BSRR =  u32PinMask;
#else
        GPIOB->BSRR = (u32PinMask << 16);
#endif
    }
    else
    {
#if (LED_ON_LEVEL == 1u)
        GPIOB->BSRR = (u32PinMask << 16);
#else
        GPIOB->BSRR =  u32PinMask;
#endif
    }
}

static void LED_SetColor(uint8_t u8RgbBits)
{
    LED_SetOne(LED_R_MASK, (u8RgbBits & 0x04u) ? 1u : 0u);
    LED_SetOne(LED_G_MASK, (u8RgbBits & 0x02u) ? 1u : 0u);
    LED_SetOne(LED_B_MASK, (u8RgbBits & 0x01u) ? 1u : 0u);
}

static void LED_AllOff(void)
{
#if (LED_ON_LEVEL == 1u)
    GPIOB->BSRR = (LED_MASK_ALL << 16);
#else
    GPIOB->BSRR =  LED_MASK_ALL;
#endif
}

static void LED_Cycle_Set(uint8_t u8On)
{
    s_ledCycleOn = u8On;
    if (u8On)
    {
        s_ledIndex  = 0u;
        s_ledNextMs = Millis();
        LED_SetColor(SevenColorBits[0]);
    }
    else
    {
        LED_AllOff();
    }
}

static void LED_Task(void)
{
    uint32_t now;

    if (s_ledCycleOn == 0u)
    {
        return;
    }

    now = Millis();
    if ((now - s_ledNextMs) >= LED_DELAY_MS)
    {
        s_ledNextMs = now;
        s_ledIndex++;
        if (s_ledIndex >= 7u)
        {
            s_ledIndex = 0u;
        }
        LED_SetColor(SevenColorBits[s_ledIndex]);
    }
}

static void BEEP_SetOn(uint8_t u8On)
{
#if (BEEP_ON_LEVEL == 1u)
    if (u8On)
    {
        GPIOA->BSRR =  BEEP_PIN_MASK;
    }
    else
    {
        GPIOA->BSRR = (BEEP_PIN_MASK << 16);
    }
#else
    if (u8On)
    {
        GPIOA->BSRR = (BEEP_PIN_MASK << 16);
    }
    else
    {
        GPIOA->BSRR =  BEEP_PIN_MASK;
    }
#endif
}

/* ================= 外设初始化 ================= */

static void LED_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;

    GPIOB->CRL &= ~(0x0Fu <<  0u);
    GPIOB->CRL |=  (0x03u <<  0u);
    GPIOB->CRL &= ~(0x0Fu <<  4u);
    GPIOB->CRL |=  (0x03u <<  4u);
    GPIOB->CRL &= ~(0x0Fu << 20u);
    GPIOB->CRL |=  (0x03u << 20u);

    LED_AllOff();
}

static void BEEP_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;

    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

#if (BEEP_ON_LEVEL == 1u)
    GPIOA->BSRR = (BEEP_PIN_MASK << 16);
#else
    GPIOA->BSRR =  BEEP_PIN_MASK;
#endif
}

static void KEY_EXTI_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    GPIOA->CRL &= ~(0x0Fu << 0u);
    GPIOA->CRL |=  (0x04u << 0u);

    GPIOC->CRH &= ~(0x0Fu << ((13u - 8u) * 4u));
    GPIOC->CRH |=  (0x04u << ((13u - 8u) * 4u));

    AFIO->EXTICR[0] &= ~(0x000Fu << 0u);
    AFIO->EXTICR[3] &= ~(0x000Fu << 4u);
    AFIO->EXTICR[3] |=  (0x0002u << 4u);

    EXTI->IMR  |=  (1u << 0) | (1u << 13);
    EXTI->RTSR |=  (1u << 0) | (1u << 13);
    EXTI->FTSR &= ~((1u << 0) | (1u << 13));
    EXTI->PR    =  (1u << 0) | (1u << 13);

    NVIC_ENABLE_IRQ(EXTI0_IRQn);
    NVIC_ENABLE_IRQ(EXTI15_10_IRQn);
}

/**
 * @brief  USART1 初始化：PA9/PA10，115200-8N1，轮询方式
 */
static void USART1_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9(TX): 复用推挽；PA10(RX): 浮空输入 */
    GPIOA->CRH &= ~(0x0Fu << 4u);
    GPIOA->CRH |=  (0x0Bu << 4u);
    GPIOA->CRH &= ~(0x0Fu << 8u);
    GPIOA->CRH |=  (0x04u << 8u);

    /* 先设波特率和其他参数，最后开 UE（更稳妥的初始化顺序） */
    USART1->BRR = (uint16_t)(SystemCoreClock / USART1_BAUD);
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE;   /* 先不开 UE */
    USART1->CR2 = 0u;
    USART1->CR3 = 0u;
    USART1->CR1 |= USART_CR1_UE;                 /* 最后使能 USART */
}

/**
 * @brief  上电自检：白灯闪 + 蜂鸣器响，确认程序已运行
 */
static void Startup_SelfTest(void)
{
    LED_SetColor(0x07u);        /* 白 */
    BEEP_SetOn(1u);
    Delay_ms(300u);
    LED_AllOff();
    BEEP_SetOn(0u);
    Delay_ms(300u);
}

/* ================= 主函数 ================= */

int main(void)
{
    SystemInit();                            /* 72MHz */
    SysTick_Config(SystemCoreClock / 1000u); /* 1ms 时基 */

    LED_GPIO_Init();
    BEEP_GPIO_Init();
    KEY_EXTI_Init();
    USART1_Init();

    Startup_SelfTest();      /* 上电白灯闪一下、蜂鸣器响一下 */

    LED_Cycle_Set(0u);
    BEEP_SetOn(s_beepOn);

    USART1_SendString("USART1 Ready  1=LED ON  2=LED OFF  3=BEEP ON  4=BEEP OFF  0=ALL OFF\r\n");

    while (1)
    {
        LED_Task();       /* 七色循环 */
        USART1_Poll();    /* 串口轮询接收 + 回显 + 命令 */
    }
}

/********************************* END OF FILE ********************************/
