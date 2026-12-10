/**
 * @file    main.c
 * @brief   STM32F103VET6：PA0(KEY1) 开关控制 LED，PC13(KEY2) 开关控制蜂鸣器
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    纯寄存器操作，不依赖标准外设库
 *
 * 硬件对应关系（野火指南者原理图）：
 *   PA0  -> KEY1（按键按下 = 高电平，松开 = 低电平，板上已有下拉）
 *   PC13 -> KEY2（按键按下 = 高电平，松开 = 低电平，板上已有下拉）
 *   PB0 / PB1 / PB5 -> RGB LED 的 R / G / B（共阳，低电平点亮）
 *   PA8             -> 蜂鸣器（高电平响）
 *
 * 控制逻辑：
 *   按一下 KEY1，LED 七色循环开 / 关翻转（开时红→绿→蓝→黄→青→品红→白循环，
 *   关时三色全灭）；按一下 KEY2，蜂鸣器响 / 停状态翻转。
 *   按键带 20ms 软件消抖，松开后再按才会触发下一次翻转。
 *   LED 七色切换与按键扫描互不阻塞，蜂鸣器响时颜色照样循环。
 */

/* STM32F103VET6 属于大容量(HD)产品；若 Keil 工程已定义则不会重复定义 */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= 用户配置 ================= */

/* 按键控制模式：
 *   1 = 开关模式：按一下翻转状态（再按一下关闭）
 *   0 = 按住模式：按下时开启，松开时关闭
 */
#define KEY_CTRL_MODE       1u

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

/* 按键 */
#define KEY1_PORT           GPIOA
#define KEY1_MASK           (1u << 0)       /* PA0 */
#define KEY2_PORT           GPIOC
#define KEY2_MASK           (1u << 13)      /* PC13 */

/* LED */
#define LED_R_MASK          (1u << 0)       /* PB0 */
#define LED_G_MASK          (1u << 1)       /* PB1 */
#define LED_B_MASK          (1u << 5)       /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

/* 蜂鸣器 */
#define BEEP_PIN_MASK       (1u << 8)       /* PA8 */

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

/* ================= 1ms 时基 ================= */

static volatile uint32_t g_u32Tick = 0u;

void SysTick_Handler(void)
{
    g_u32Tick++;
}

static uint32_t Millis(void)
{
    return g_u32Tick;
}

/* ================= LED / 蜂鸣器输出 ================= */

/**
 * @brief  控制单个 LED 引脚点亮/熄灭
 */
static void LED_SetOne(uint32_t u32PinMask, uint8_t u8On)
{
    if (u8On)
    {
#if (LED_ON_LEVEL == 1u)
        GPIOB->BSRR =  u32PinMask;          /* 输出高 -> 点亮 */
#else
        GPIOB->BSRR = (u32PinMask << 16);   /* 输出低 -> 点亮 */
#endif
    }
    else
    {
#if (LED_ON_LEVEL == 1u)
        GPIOB->BSRR = (u32PinMask << 16);   /* 输出低 -> 熄灭 */
#else
        GPIOB->BSRR =  u32PinMask;          /* 输出高 -> 熄灭 */
#endif
    }
}

/**
 * @brief  设置 RGB 组合颜色，u8RgbBits: bit2=R, bit1=G, bit0=B
 */
static void LED_SetColor(uint8_t u8RgbBits)
{
    LED_SetOne(LED_R_MASK, (u8RgbBits & 0x04u) ? 1u : 0u);
    LED_SetOne(LED_G_MASK, (u8RgbBits & 0x02u) ? 1u : 0u);
    LED_SetOne(LED_B_MASK, (u8RgbBits & 0x01u) ? 1u : 0u);
}

/**
 * @brief  RGB 三色全部熄灭
 */
static void LED_AllOff(void)
{
#if (LED_ON_LEVEL == 1u)
    GPIOB->BSRR = (LED_MASK_ALL << 16);
#else
    GPIOB->BSRR =  LED_MASK_ALL;
#endif
}

/* 七色循环状态 */
static uint8_t  s_ledCycleOn = 0u;      /* 1 = 七色循环开启 */
static uint8_t  s_ledIndex   = 0u;
static uint32_t s_ledNextMs  = 0u;

/**
 * @brief  开启/关闭 LED 七色循环
 */
static void LED_Cycle_Set(uint8_t u8On)
{
    s_ledCycleOn = u8On;
    if (u8On)
    {
        s_ledIndex  = 0u;
        s_ledNextMs = Millis();
        LED_SetColor(SevenColorBits[0]);    /* 从红色开始 */
    }
    else
    {
        LED_AllOff();
    }
}

/**
 * @brief  LED 七色循环任务（非阻塞，放入主循环）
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

/**
 * @brief  设置蜂鸣器响/停
 */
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

/**
 * @brief  初始化 PB0/PB1/PB5 推挽输出，初始全灭
 */
static void LED_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;

    GPIOB->CRL &= ~(0x0Fu <<  0u);          /* PB0 */
    GPIOB->CRL |=  (0x03u <<  0u);
    GPIOB->CRL &= ~(0x0Fu <<  4u);          /* PB1 */
    GPIOB->CRL |=  (0x03u <<  4u);
    GPIOB->CRL &= ~(0x0Fu << 20u);          /* PB5 */
    GPIOB->CRL |=  (0x03u << 20u);

#if (LED_ON_LEVEL == 1u)
    GPIOB->BSRR = (LED_MASK_ALL << 16);     /* 关灯 */
#else
    GPIOB->BSRR =  LED_MASK_ALL;            /* 关灯 */
#endif
}

/**
 * @brief  初始化 PA8 推挽输出，初始蜂鸣器关闭
 */
static void BEEP_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;

    /* PA8 在 CRH 中，每组配置占 4bit：CNF=00, MODE=11 -> 0x3 */
    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

#if (BEEP_ON_LEVEL == 1u)
    GPIOA->BSRR = (BEEP_PIN_MASK << 16);    /* 关蜂鸣器 */
#else
    GPIOA->BSRR =  BEEP_PIN_MASK;
#endif
}

/* ================= 按键输入与消抖 ================= */

typedef struct
{
    GPIO_TypeDef *port;
    uint32_t      pinMask;
    uint8_t       stable;       /* 消抖后的按下状态：1=按下 */
    uint8_t       lastRaw;      /* 上一次采样到的有效电平状态 */
    uint8_t       pressEvent;   /* 新按下事件，供主循环消费 */
    uint32_t      changeMs;     /* 电平变化时刻 */
} KeyCtrl_t;

static KeyCtrl_t s_keyLed  = { KEY1_PORT, KEY1_MASK, 0u, 0u, 0u, 0u };
static KeyCtrl_t s_keyBeep = { KEY2_PORT, KEY2_MASK, 0u, 0u, 0u, 0u };

/**
 * @brief  初始化 PA0、PC13 为浮空输入（指南者按键外部已有下拉）
 */
static void KEY_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN;

    /* PA0 在 CRL：CNF=01, MODE=00 -> 0x4，浮空输入 */
    GPIOA->CRL &= ~(0x0Fu << 0u);
    GPIOA->CRL |=  (0x04u << 0u);

    /* PC13 在 CRH：CNF=01, MODE=00 -> 0x4，浮空输入 */
    GPIOC->CRH &= ~(0x0Fu << ((13u - 8u) * 4u));
    GPIOC->CRH |=  (0x04u << ((13u - 8u) * 4u));
}

/**
 * @brief  按键状态刷新（消抖 + 上升沿事件）
 */
static void Key_Update(KeyCtrl_t *pKey)
{
    uint8_t  raw;
    uint32_t now;

    raw = ((pKey->port->IDR & pKey->pinMask) != 0u) ? 1u : 0u;
#if (KEY_ON_LEVEL == 0u)
    raw = (raw == 0u) ? 1u : 0u;    /* 低电平有效的按键 */
#endif

    now = Millis();

    if (raw != pKey->lastRaw)
    {
        pKey->lastRaw  = raw;
        pKey->changeMs = now;
    }

    if ((now - pKey->changeMs) >= KEY_DEBOUNCE_MS)
    {
        if (pKey->stable != raw)
        {
            pKey->stable = raw;
            if (raw != 0u)
            {
                pKey->pressEvent = 1u;      /* 一次新的按下 */
            }
        }
    }
}

/* ================= 主函数 ================= */

int main(void)
{
    uint8_t beepOn = 0u;

    SystemInit();                            /* 系统时钟初始化（通常 72MHz） */
    SysTick_Config(SystemCoreClock / 1000u); /* 1ms SysTick 中断 */

    LED_GPIO_Init();
    BEEP_GPIO_Init();
    KEY_GPIO_Init();

    LED_Cycle_Set(0u);      /* 初始：LED 七色循环关闭，三色全灭 */
    BEEP_SetOn(beepOn);

    while (1)
    {
        Key_Update(&s_keyLed);
        Key_Update(&s_keyBeep);
        LED_Task();         /* 七色循环由时基推进，不阻塞按键和蜂鸣器 */

        /* KEY1(PA0) 控制 LED 七色循环开 / 关 */
        if (s_keyLed.pressEvent != 0u)
        {
            s_keyLed.pressEvent = 0u;
#if (KEY_CTRL_MODE == 1u)
            LED_Cycle_Set(s_ledCycleOn == 0u ? 1u : 0u);  /* 开关模式：按一下翻转 */
#else
            LED_Cycle_Set(1u);                            /* 按住模式：按下开 */
#endif
        }
#if (KEY_CTRL_MODE == 0u)
        else if (s_keyLed.stable == 0u)
        {
            LED_Cycle_Set(0u);                            /* 按住模式：松开就关 */
        }
#endif

        /* KEY2(PC13) 控制蜂鸣器 */
        if (s_keyBeep.pressEvent != 0u)
        {
            s_keyBeep.pressEvent = 0u;
#if (KEY_CTRL_MODE == 1u)
            beepOn = (beepOn == 0u) ? 1u : 0u;
#else
            beepOn = 1u;
#endif
            BEEP_SetOn(beepOn);
        }
#if (KEY_CTRL_MODE == 0u)
        else if (s_keyBeep.stable == 0u)
        {
            beepOn = 0u;
            BEEP_SetOn(beepOn);
        }
#endif
    }
}

/********************************* END OF FILE ********************************/
