/**
 * @file    main.c
 * @brief   STM32F103VET6：RGB 七色循环 + 蜂鸣器 SOS（三短三长三短）
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    纯寄存器操作，不依赖标准外设库；两个功能非阻塞同时运行
 *
 * 硬件连接（与原两份代码保持一致）：
 *   PB0 -> R，PB1 -> G，PB5 -> B（共阳：低电平点亮）
 *   PA8 -> 蜂鸣器（高电平响）
 *
 * 合并说明：
 *   原 LED 代码用 SysTick 中断做毫秒时基，原蜂鸣器代码用查询 SysTick 做阻塞延时。
 *   两者不能简单拼在一起，否则蜂鸣器响的时候 LED 会卡住不变色。
 *   本程序统一用 SysTick 中断提供 1ms 时基，LED 和蜂鸣器各自用状态机推进，
 *   因此蜂鸣器按 SOS 节奏鸣叫的同时，RGB 灯仍在每 500ms 循环七色。
 */

/* STM32F103VET6 属于大容量(HD)产品；若 Keil 工程已定义则不会重复定义 */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= 用户配置 ================= */

/* LED 有效电平：0 = 共阳极（低电平点亮），1 = 共阴极（高电平点亮） */
#define LED_ON_LEVEL        0u

/* 每种颜色停留时间(ms) */
#define LED_DELAY_MS        500u

/* 蜂鸣器有效电平：1 = 高电平响，0 = 低电平响 */
#define BEEP_ON_LEVEL       1u

/* SOS 时序参数 */
#define BEEP_LOOP_TIMES     1u      /* 鸣叫组数：1 组 */
#define BEEP_SHORT_MS       120u    /* 短鸣 */
#define BEEP_LONG_MS        500u    /* 长鸣 */
#define BEEP_GAP_MS         150u    /* 每声之间的间隔 */
#define BEEP_ROUND_GAP_MS   800u    /* 组间间隔（只有 1 组时不会用到） */

/* ================= 引脚定义 ================= */

#define LED_R_MASK          (1u << 0)       /* PB0 */
#define LED_G_MASK          (1u << 1)       /* PB1 */
#define LED_B_MASK          (1u << 5)       /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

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

/* SOS 序列：三短 + 三长 + 三短 */
static const uint32_t BeepPattern[] =
{
    BEEP_SHORT_MS, BEEP_SHORT_MS, BEEP_SHORT_MS,
    BEEP_LONG_MS,  BEEP_LONG_MS,  BEEP_LONG_MS,
    BEEP_SHORT_MS, BEEP_SHORT_MS, BEEP_SHORT_MS
};
#define BEEP_PATTERN_LEN  (sizeof(BeepPattern) / sizeof(BeepPattern[0]))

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

/* 保留一个阻塞延时函数，方便需要时使用（注意：调用期间 LED 不会刷新） */
static void Delay_ms(uint32_t u32Ms)
{
    uint32_t u32Start = g_u32Tick;
    while ((g_u32Tick - u32Start) < u32Ms)
    {
        /* 等待 SysTick 中断累加 */
    }
}

/* ================= LED 底层操作 ================= */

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
 * @brief  初始化 PB0/PB1/PB5 为推挽输出，初始全灭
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
    GPIOB->BSRR = (LED_MASK_ALL << 16);     /* 输出低，熄灭 */
#else
    GPIOB->BSRR =  LED_MASK_ALL;            /* 输出高，熄灭 */
#endif
}

/* ================= 蜂鸣器底层操作 ================= */

#if (BEEP_ON_LEVEL == 1u)
  #define BEEP_ON()   (GPIOA->BSRR =  BEEP_PIN_MASK)
  #define BEEP_OFF()  (GPIOA->BSRR = (BEEP_PIN_MASK << 16))
#else
  #define BEEP_ON()   (GPIOA->BSRR = (BEEP_PIN_MASK << 16))
  #define BEEP_OFF()  (GPIOA->BSRR =  BEEP_PIN_MASK)
#endif

/**
 * @brief  初始化 PA8 为推挽输出，初始关闭蜂鸣器
 */
static void BEEP_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;

    /* PA8 属于 CRH，每引脚占 4bit：CNF=00, MODE=11 -> 0x3 */
    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

    BEEP_OFF();
}

/* ================= 非阻塞任务 ================= */

/* LED 七色循环任务 */
static uint8_t  s_ledIndex   = 0u;
static uint32_t s_ledNextMs  = 0u;

static void LED_Task(void)
{
    uint32_t now = Millis();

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

/* 蜂鸣器 SOS 状态机 */
typedef enum
{
    BEEP_ST_IDLE = 0u,
    BEEP_ST_ON,
    BEEP_ST_GAP,
    BEEP_ST_ROUND_GAP
} BeepState;

static BeepState  s_beepState   = BEEP_ST_IDLE;
static uint8_t    s_beepIndex   = 0u;
static uint8_t    s_beepRound   = 0u;
static uint32_t   s_beepNextMs  = 0u;

static void BEEP_Start(void)
{
    s_beepRound  = 0u;
    s_beepIndex  = 0u;
    s_beepNextMs = Millis();
    s_beepState  = BEEP_ST_ON;
    BEEP_ON();
}

static void BEEP_Task(void)
{
    uint32_t now = Millis();

    switch (s_beepState)
    {
        case BEEP_ST_ON:
            if ((now - s_beepNextMs) >= BeepPattern[s_beepIndex])
            {
                BEEP_OFF();
                s_beepIndex++;
                s_beepNextMs = now;

                if (s_beepIndex >= BEEP_PATTERN_LEN)
                {
                    s_beepRound++;
                    if (s_beepRound >= BEEP_LOOP_TIMES)
                    {
                        s_beepState = BEEP_ST_IDLE;   /* 全部完成，保持关闭 */
                    }
                    else
                    {
                        s_beepState   = BEEP_ST_ROUND_GAP;
                    }
                }
                else
                {
                    s_beepState = BEEP_ST_GAP;
                }
            }
            break;

        case BEEP_ST_GAP:
            if ((now - s_beepNextMs) >= BEEP_GAP_MS)
            {
                BEEP_ON();
                s_beepNextMs = now;
                s_beepState  = BEEP_ST_ON;
            }
            break;

        case BEEP_ST_ROUND_GAP:
            if ((now - s_beepNextMs) >= BEEP_ROUND_GAP_MS)
            {
                s_beepIndex  = 0u;
                s_beepNextMs = now;
                s_beepState  = BEEP_ST_ON;
                BEEP_ON();
            }
            break;

        case BEEP_ST_IDLE:
        default:
            break;
    }
}

/* ================= 主函数 ================= */

int main(void)
{
    SystemInit();                            /* 系统时钟初始化（通常 72MHz） */
    SysTick_Config(SystemCoreClock / 1000u); /* 配置 1ms SysTick 中断 */

    LED_GPIO_Init();
    BEEP_GPIO_Init();

    /* 先显示第一种颜色（红），再启动 SOS 鸣叫 */
    s_ledNextMs = Millis();
    LED_SetColor(SevenColorBits[0]);
    BEEP_Start();

    while (1)
    {
        LED_Task();    /* RGB 灯持续七色循环 */
        BEEP_Task();   /* 蜂鸣器按 SOS 节奏鸣叫，完成后自动停止 */
    }
}

/********************************* END OF FILE ********************************/
