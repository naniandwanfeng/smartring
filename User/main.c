/**
 * @file    main.c
 * @brief   STM32F103VET6 ?? PB0/PB1/PB5 ?? RGB ?,??????
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    ??????,????????
 *
 * ????(??????):
 *   PB0 -> R(?)
 *   PB1 -> G(?)
 *   PB5 -> B(?)
 *
 * ??:??????????????
 */

/* STM32F103VET6 ?????(HD)??;? Keil ???????????? */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= ???? ================= */

/* LED ????:
 *   0 = ?????,IO ????????
 *   1 = ?????,IO ????????
 * ????????????
 */
#define LED_ON_LEVEL        0u

/* ????????(ms) */
#define LED_DELAY_MS        500u

/* ================= ???? ================= */
#define LED_R_MASK          (1u << 0)       /* PB0 */
#define LED_G_MASK          (1u << 1)       /* PB1 */
#define LED_B_MASK          (1u << 5)       /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

/* ????:bit2=R, bit1=G, bit0=B */
static const uint8_t SevenColorBits[7] =
{
    0x04,   /* ?   R       */
    0x02,   /* ?     G     */
    0x01,   /* ?       B   */
    0x06,   /* ?   R+G     */
    0x03,   /* ?     G+B   */
    0x05,   /* ?? R+  B   */
    0x07    /* ?   R+G+B   */
};

/* ================= 1ms ?? ================= */
static volatile uint32_t g_u32Tick = 0u;

void SysTick_Handler(void)
{
    g_u32Tick++;
}

static void Delay_ms(uint32_t u32Ms)
{
    uint32_t u32Start = g_u32Tick;
    while ((g_u32Tick - u32Start) < u32Ms)
    {
        /* ?? SysTick ???? */
    }
}

/* ================= ???? ================= */

/**
 * @brief  ????????/??
 * @param  u32PinMask: ?????,? LED_R_MASK
 * @param  u8On: 1=??, 0=??
 */
static void LED_SetOne(uint32_t u32PinMask, uint8_t u8On)
{
    if (u8On)
    {
#if (LED_ON_LEVEL == 1u)
        GPIOB->BSRR =  u32PinMask;          /* ??? -> ?? */
#else
        GPIOB->BSRR = (u32PinMask << 16);   /* ??? -> ?? */
#endif
    }
    else
    {
#if (LED_ON_LEVEL == 1u)
        GPIOB->BSRR = (u32PinMask << 16);   /* ??? -> ?? */
#else
        GPIOB->BSRR =  u32PinMask;          /* ??? -> ?? */
#endif
    }
}

/**
 * @brief  ?? RGB ????
 * @param  u8RgbBits: bit2=R, bit1=G, bit0=B
 */
static void LED_SetColor(uint8_t u8RgbBits)
{
    LED_SetOne(LED_R_MASK, (u8RgbBits & 0x04u) ? 1u : 0u);
    LED_SetOne(LED_G_MASK, (u8RgbBits & 0x02u) ? 1u : 0u);
    LED_SetOne(LED_B_MASK, (u8RgbBits & 0x01u) ? 1u : 0u);
}

/**
 * @brief  ??? PB0/PB1/PB5 ?????,????
 */
static void LED_GPIO_Init(void)
{
    /* 1. ?? GPIOB ??(APB2) */
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;

    /* 2. PB0/PB1/PB5 ?????????,50MHz
     *    CRL ???? 4bit:CNF=00, MODE=11 -> 0x3
     */
    GPIOB->CRL &= ~(0x0Fu <<  0u);          /* PB0: ???? */
    GPIOB->CRL |=  (0x03u <<  0u);

    GPIOB->CRL &= ~(0x0Fu <<  4u);          /* PB1 */
    GPIOB->CRL |=  (0x03u <<  4u);

    GPIOB->CRL &= ~(0x0Fu << 20u);          /* PB5 */
    GPIOB->CRL |=  (0x03u << 20u);

    /* 3. ????:????(??????) */
#if (LED_ON_LEVEL == 1u)
    GPIOB->BSRR = (LED_MASK_ALL << 16);     /* ???,?? */
#else
    GPIOB->BSRR =  LED_MASK_ALL;            /* ???,?? */
#endif
}

/* ================= ??? ================= */
int main(void)
{
    uint8_t i;

    SystemInit();                           /* ???????(?? 72MHz) */
    SysTick_Config(SystemCoreClock / 1000u);/* ?? 1ms  systick ?? */

    LED_GPIO_Init();

    while (1)
    {
        for (i = 0u; i < 7u; i++)
        {
            LED_SetColor(SevenColorBits[i]);
            Delay_ms(LED_DELAY_MS);
        }
    }
}
