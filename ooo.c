/**
 * @file    main.c
 * @brief   STM32F103VET6：外部中断(EXTI)按键控制 RGB 七色灯 + 蜂鸣器
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    纯寄存器操作，不依赖标准外设库
 *
 * 硬件对应关系（野火指南者原理图）：
 *   PA0  -> KEY1，接到 EXTI0
 *   PC13 -> KEY2，接到 EXTI13
 *   PB0 / PB1 / PB5 -> RGB LED 的 R / G / B（共阳，低电平点亮）
 *   PA8             -> 蜂鸣器（高电平响）
 *
 * 中断分工：
 *   EXTI0  ：PA0 按键上升沿触发，切换 LED 七色循环开 / 关
 *   EXTI13 ：PC13 按键上升沿触发，切换蜂鸣器响 / 停
 *   SysTick：1ms 时基，非阻塞推进七色循环
 *
 * 说明：
 *   按键按下 = 高电平（指南者外部下拉），所以只使能 EXTI 上升沿触发。
 *   中断里只置标志位并做 20ms 消抖，实际动作放到主循环执行，避免在 ISR 里做耗时操作。
 */

/* STM32F103VET6 属于大容量(HD)产品；若 Keil 工程已定义则不会重复定义 */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= 用户配置 ================= */

/* 按键按下时的有效电平：指南者为 1（高电平） */
#define KEY_ON_LEVEL        1u

/* 按键消抖时间(ms) */
#define KEY_DEBOUNCE_MS     20u

/* LED 有效电平：0 = 共阳极（低电平点亮），1 = 共阴极（高电平点亮） */
#define LED_ON_LEVEL        0u

/* 蜂鸣器有效电平：1 = 高电平响，0 = 低电平响 */
#define BEEP_ON_LEVEL       1u

/* 七色循环中每种颜色停留时间(ms) */
#define LED_DELAY_MS        500u

/* ================= 引脚定义 ================= */

/* 按键与 EXTI */
#define KEY1_PORT           GPIOA
#define KEY1_MASK           (1u << 0)       /* PA0 -> EXTI0 */
#define KEY2_PORT           GPIOC
#define KEY2_MASK           (1u << 13)      /* PC13 -> EXTI13 */

/* LED */
#define LED_R_MASK          (1u << 0)       /* PB0 */
#define LED_G_MASK          (1u << 1)       /* PB1 */
#define LED_B_MASK          (1u << 5)       /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

/* 蜂鸣器 */
#define BEEP_PIN_MASK       (1u << 8)       /* PA8 */

/* NVIC 使能宏（自动适配 IRQn > 31 的情况） */
#define NVIC_ENABLE_IRQ(IRQn) \
    (NVIC->ISER[(uint32_t)(IRQn) >> 5] |= (1u << ((uint32_t)(IRQn) & 0x1Fu)))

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
static volatile uint8_t  g_ledKeyFlag     = 0u;   /* EXTI0 按键事件 */
static volatile uint8_t  g_beepKeyFlag    = 0u;   /* EXTI13 按键事件 */
static volatile uint32_t g_ledKeyLastMs   = 0u;   /* 上次 LED 按键时间，用于消抖 */
static volatile uint32_t g_beepKeyLastMs  = 0u;   /* 上次蜂鸣器按键时间，用于消抖 */

static uint8_t  s_ledCycleOn = 0u;               /* 七色循环是否开启 */
static uint8_t  s_ledIndex   = 0u;
static uint32_t s_ledNextMs  = 0u;

/* ================= 中断服务函数 ================= */

/**
 * @brief  SysTick 1ms 中断：提供毫秒时基
 */
void SysTick_Handler(void)
{
    g_u32Tick++;
}

static uint32_t Millis(void)
{
    return g_u32Tick;
}

/**
 * @brief  EXTI0 中断：PA0(KEY1) 按下，切换 LED 七色循环
 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & (1u << 0)) != 0u)
    {
        EXTI->PR = (1u << 0);                 /* 清中断标志：写 1 清零 */

        if ((Millis() - g_ledKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_ledKeyLastMs = Millis();
            g_ledKeyFlag   = 1u;              /* 交给主循环处理 */
        }
    }
}

/**
 * @brief  EXTI15_10 中断：PC13(KEY2) 按下，切换蜂鸣器
 */
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & (1u << 13)) != 0u)
    {
        EXTI->PR = (1u << 13);                /* 清中断标志 */

        if ((Millis() - g_beepKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_beepKeyLastMs = Millis();
            g_beepKeyFlag   = 1u;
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

/**
 * @brief  七色循环任务（由 SysTick 时基驱动，主循环调用）
 */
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

/* =================  GPIO 初始化  ================= */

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

    /* PA8 在 CRH，第 0 组：CNF=00, MODE=11 -> 0x3 */
    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

#if (BEEP_ON_LEVEL == 1u)
    GPIOA->BSRR = (BEEP_PIN_MASK << 16);
#else
    GPIOA->BSRR =  BEEP_PIN_MASK;
#endif
}

/**
 * @brief  初始化 PA0 / PC13 为浮空输入，并配置 EXTI0 / EXTI13 上升沿中断
 */
static void KEY_EXTI_Init(void)
{
    /* 1. GPIO 时钟 + AFIO 时钟 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    /* 2. PA0 / PC13 浮空输入（指南者按键外部已有下拉） */
    GPIOA->CRL &= ~(0x0Fu << 0u);
    GPIOA->CRL |=  (0x04u << 0u);                 /* CNF=01, MODE=00 */

    GPIOC->CRH &= ~(0x0Fu << ((13u - 8u) * 4u));
    GPIOC->CRH |=  (0x04u << ((13u - 8u) * 4u));

    /* 3. EXTI 线来源选择：EXTI0 -> PA0，EXTI13 -> PC13 */
    AFIO->EXTICR[0] &= ~(0x000Fu << 0u);          /* 线0：端口 A = 0x0 */
    AFIO->EXTICR[3] &= ~(0x000Fu << 4u);          /* 线13：在 EXTICR4 的第 1 个字段 */
    AFIO->EXTICR[3] |=  (0x0002u << 4u);          /* 端口 C = 0x2 */

    /* 4. EXTI 配置：使能线0、线13，上升沿触发，清掉残留标志 */
    EXTI->IMR  |=  (1u << 0) | (1u << 13);
    EXTI->RTSR |=  (1u << 0) | (1u << 13);
    EXTI->FTSR &= ~((1u << 0) | (1u << 13));
    EXTI->PR    =  (1u << 0) | (1u << 13);

    /* 5. NVIC 使能 EXTI0 与 EXTI15_10 中断 */
    NVIC_ENABLE_IRQ(EXTI0_IRQn);
    NVIC_ENABLE_IRQ(EXTI15_10_IRQn);
}

/* ================= 主函数 ================= */

int main(void)
{
    uint8_t beepOn = 0u;

    SystemInit();                            /* 系统时钟初始化（通常 72MHz） */
    SysTick_Config(SystemCoreClock / 1000u); /* 1ms SysTick 中断 */

    LED_GPIO_Init();
    BEEP_GPIO_Init();
    KEY_EXTI_Init();

    LED_Cycle_Set(0u);      /* 初始：七色循环关，RGB 全灭 */
    BEEP_SetOn(beepOn);

    while (1)
    {
        /* 七色循环由时基推进（非阻塞） */
        LED_Task();

        /* 处理 EXTI0 中断置起的标志：切换 LED 七色循环 */
        if (g_ledKeyFlag != 0u)
        {
            g_ledKeyFlag = 0u;
            LED_Cycle_Set(s_ledCycleOn == 0u ? 1u : 0u);
        }

        /* 处理 EXTI13 中断置起的标志：切换蜂鸣器 */
        if (g_beepKeyFlag != 0u)
        {
            g_beepKeyFlag = 0u;
            beepOn = (beepOn == 0u) ? 1u : 0u;
            BEEP_SetOn(beepOn);
        }
    }
}

/********************************* END OF FILE ********************************/
