/**
 * @file    main.c
 * @brief   STM32F103VET6 综合程序：USART1 回响 + 外部中断控制七色灯/蜂鸣器
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    纯寄存器操作，不依赖标准外设库
 *
 * 功能与引脚（野火指南者）：
 *   USART1 TX/RX : PA9 / PA10，115200-8N1，接板载 CH340G
 *   KEY1 / EXTI0 : PA0   按下切换 RGB 七色循环开 / 关
 *   KEY2 / EXTI13: PC13  按下切换蜂鸣器响 / 停
 *   RGB LED      : PB0 / PB1 / PB5（共阳，低电平点亮）
 *   蜂鸣器       : PA8（高电平响）
 *
 * 中断分工：
 *   USART1_IRQHandler : 接收字节入队，TXE 中断逐字节回显
 *   EXTI0_IRQHandler  : PA0 按键，5ms 消抖后直接翻转七色循环
 *   EXTI15_10_IRQHandler : PC13 按键，5ms 消抖后直接翻转蜂鸣器
 *   SysTick_Handler   : 1ms 时基，非阻塞推进七色循环
 */

/* STM32F103VET6 属于大容量(HD)产品；若 Keil 工程已定义则不会重复定义 */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= 用户配置 ================= */

#define USART1_BAUD         115200u
#define TXBUF_SIZE          64u                 /* 串口发送环形缓冲区大小 */

#define KEY_DEBOUNCE_MS     5u                  /* 按键消抖(ms)，调小响应更快 */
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

/* 串口发送环形缓冲区 */
static volatile uint8_t  s_txBuf[TXBUF_SIZE];
static volatile uint16_t s_txHead = 0u;
static volatile uint16_t s_txTail = 0u;

/* 中断中使用的函数提前声明 */
static void LED_Cycle_Set(uint8_t u8On);
static void BEEP_SetOn(uint8_t u8On);
static void USART1_Command(uint8_t u8Data);

/* ================= 基础时基 ================= */

static uint32_t Millis(void)
{
    return g_u32Tick;
}

void SysTick_Handler(void)
{
    g_u32Tick++;
}

/* ================= 串口命令解析 ================= */

/**
 * @brief  解析收到的字符/数值并执行动作
 * @note   支持两种输入：
 *         1) 不勾“十六进制发送”，输入字符 '1'~'4'（ASCII 0x31~0x34）
 *         2) 勾“十六进制发送”，输入 01~04（或直接输入 31~34 也行）
 */
static void USART1_Command(uint8_t u8Data)
{
    uint8_t cmd = u8Data;

    /* 把 ASCII 数字 '0'~'9' 转成数值 0~9 */
    if ((u8Data >= (uint8_t)'0') && (u8Data <= (uint8_t)'9'))
    {
        cmd = (uint8_t)(u8Data - (uint8_t)'0');
    }

    switch (cmd)
    {
        case 1u:            /* '1' / 0x01：开启七色循环 */
            LED_Cycle_Set(1u);
            break;

        case 2u:            /* '2' / 0x02：关闭 LED */
            LED_Cycle_Set(0u);
            break;

        case 3u:            /* '3' / 0x03：蜂鸣器响 */
            s_beepOn = 1u;
            BEEP_SetOn(s_beepOn);
            break;

        case 4u:            /* '4' / 0x04：蜂鸣器停 */
            s_beepOn = 0u;
            BEEP_SetOn(s_beepOn);
            break;

        case 0u:            /* '0' / 0x00：全部关闭 */
            LED_Cycle_Set(0u);
            s_beepOn = 0u;
            BEEP_SetOn(s_beepOn);
            break;

        default:
            break;
    }
}

/* ================= 中断服务函数 ================= */

/**
 * @brief  EXTI0：PA0(KEY1) 按下，切换 LED 七色循环
 */
void EXTI0_IRQHandler(void)
{
    uint32_t now;

    if ((EXTI->PR & (1u << 0)) != 0u)
    {
        EXTI->PR = (1u << 0);                 /* 写 1 清标志 */
        now = Millis();

        if ((now - g_ledKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_ledKeyLastMs = now;
            LED_Cycle_Set(s_ledCycleOn == 0u ? 1u : 0u);
        }
    }
}

/**
 * @brief  EXTI15_10：PC13(KEY2) 按下，切换蜂鸣器
 */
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

/**
 * @brief  USART1：接收 -> 入队 -> TXE 中断回显
 */
void USART1_IRQHandler(void)
{
    uint8_t  u8Data;
    uint32_t u32Sr;

    u32Sr = USART1->SR;

    if ((u32Sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u)
    {
        u8Data = (uint8_t)(USART1->DR & 0xFFu);  /* 读 DR 清 RXNE/ORE */
        USART1_Command(u8Data);                  /* 解析命令：1/2 控灯，3/4 控蜂鸣器 */

        {
            uint16_t u16Next = (uint16_t)((s_txHead + 1u) % TXBUF_SIZE);
            if (u16Next != s_txTail)             /* 缓冲区未满 */
            {
                s_txBuf[s_txHead] = u8Data;
                s_txHead = u16Next;
            }
        }
        USART1->CR1 |= USART_CR1_TXEIE;          /* 打开发送中断 */
    }

    if (((USART1->SR & USART_SR_TXE) != 0u) &&
        ((USART1->CR1 & USART_CR1_TXEIE) != 0u))
    {
        if (s_txTail != s_txHead)
        {
            USART1->DR = s_txBuf[s_txTail];
            s_txTail = (uint16_t)((s_txTail + 1u) % TXBUF_SIZE);
        }
        else
        {
            USART1->CR1 &= (uint16_t)~USART_CR1_TXEIE;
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

    GPIOB->CRL &= ~(0x0Fu <<  0u);          /* PB0 */
    GPIOB->CRL |=  (0x03u <<  0u);
    GPIOB->CRL &= ~(0x0Fu <<  4u);          /* PB1 */
    GPIOB->CRL |=  (0x03u <<  4u);
    GPIOB->CRL &= ~(0x0Fu << 20u);          /* PB5 */
    GPIOB->CRL |=  (0x03u << 20u);

    LED_AllOff();
}

static void BEEP_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;

    /* PA8 在 CRH 字段0 */
    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

#if (BEEP_ON_LEVEL == 1u)
    GPIOA->BSRR = (BEEP_PIN_MASK << 16);
#else
    GPIOA->BSRR =  BEEP_PIN_MASK;
#endif
}

/**
 * @brief  PA0/PC13 浮空输入 + EXTI0/EXTI13 上升沿中断
 */
static void KEY_EXTI_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    /* PA0 浮空输入 */
    GPIOA->CRL &= ~(0x0Fu << 0u);
    GPIOA->CRL |=  (0x04u << 0u);

    /* PC13 浮空输入 */
    GPIOC->CRH &= ~(0x0Fu << ((13u - 8u) * 4u));
    GPIOC->CRH |=  (0x04u << ((13u - 8u) * 4u));

    /* EXTI 线来源：EXTI0->PA0，EXTI13->PC13 */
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
 * @brief  USART1 初始化：PA9/PA10，115200-8N1
 */
static void USART1_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9(TX): 复用推挽 0xB；PA10(RX): 浮空输入 0x4 */
    GPIOA->CRH &= ~(0x0Fu << 4u);
    GPIOA->CRH |=  (0x0Bu << 4u);
    GPIOA->CRH &= ~(0x0Fu << 8u);
    GPIOA->CRH |=  (0x04u << 8u);

    USART1->BRR = (uint16_t)(SystemCoreClock / USART1_BAUD);

    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    USART1->CR2 = 0u;
    USART1->CR3 = 0u;

    NVIC_ENABLE_IRQ(USART1_IRQn);
}

/* ================= 阻塞发送（仅上电提示用） ================= */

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

/* ================= 主函数 ================= */

int main(void)
{
    SystemInit();                            /* 72MHz */
    SysTick_Config(SystemCoreClock / 1000u); /* 1ms 时基，供七色循环与按键消抖 */

    LED_GPIO_Init();
    BEEP_GPIO_Init();
    KEY_EXTI_Init();
    USART1_Init();

    LED_Cycle_Set(0u);       /* 初始：RGB 全灭 */
    BEEP_SetOn(s_beepOn);    /* 初始：蜂鸣器停 */

    USART1_SendString("USART1 Ready  1=LED cycle ON  2=LED OFF  3=BEEP ON  4=BEEP OFF  0=ALL OFF\r\n");

    while (1)
    {
        LED_Task();          /* 七色循环由时基推进，按键动作全在中断里完成 */
    }
}

/********************************* END OF FILE ********************************/
