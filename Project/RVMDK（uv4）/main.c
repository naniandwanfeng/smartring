/**
 * @file    main.c
 * @brief   STM32F103VET6:????(EXTI)???? RGB ??? + ???
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    ??????,????????
 *
 * ??????(????????):
 *   PA0  -> KEY1,?? EXTI0
 *   PC13 -> KEY2,?? EXTI13
 *   PB0 / PB1 / PB5 -> RGB LED ? R / G / B(??,?????)
 *   PA8             -> ???(????)
 *
 * ????:
 *   EXTI0  :PA0 ???????,?? LED ????? / ?
 *   EXTI13 :PC13 ???????,?????? / ?
 *   SysTick:1ms ??,?????????
 *
 * ??:
 *   ???? = ???(???????),????? EXTI ??????
 *   ?????????? 20ms ??,???????????,??? ISR ???????
 */

/* STM32F103VET6 ?????(HD)??;? Keil ???????????? */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= ???? ================= */

/* ??????????:???? 1(???) */
#define KEY_ON_LEVEL        1u

/* ??????(ms) */
#define KEY_DEBOUNCE_MS     20u

/* LED ????:0 = ???(?????),1 = ???(?????) */
#define LED_ON_LEVEL        0u

/* ???????:1 = ????,0 = ???? */
#define BEEP_ON_LEVEL       1u

/* ?????????????(ms) */
#define LED_DELAY_MS        500u

/* ================= ???? ================= */

/* ??? EXTI */
#define KEY1_PORT           GPIOA
#define KEY1_MASK           (1u << 0)       /* PA0 -> EXTI0 */
#define KEY2_PORT           GPIOC
#define KEY2_MASK           (1u << 13)      /* PC13 -> EXTI13 */

/* LED */
#define LED_R_MASK          (1u << 0)       /* PB0 */
#define LED_G_MASK          (1u << 1)       /* PB1 */
#define LED_B_MASK          (1u << 5)       /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

/* ??? */
#define BEEP_PIN_MASK       (1u << 8)       /* PA8 */

/* NVIC ???(???? IRQn > 31 ???) */
#define NVIC_ENABLE_IRQ(IRQn) \
    (NVIC->ISER[(uint32_t)(IRQn) >> 5] |= (1u << ((uint32_t)(IRQn) & 0x1Fu)))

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

/* ================= ???? ================= */

static volatile uint32_t g_u32Tick        = 0u;
static volatile uint8_t  g_ledKeyFlag     = 0u;   /* EXTI0 ???? */
static volatile uint8_t  g_beepKeyFlag    = 0u;   /* EXTI13 ???? */
static volatile uint32_t g_ledKeyLastMs   = 0u;   /* ?? LED ????,???? */
static volatile uint32_t g_beepKeyLastMs  = 0u;   /* ?????????,???? */

static uint8_t  s_ledCycleOn = 0u;               /* ???????? */
static uint8_t  s_ledIndex   = 0u;
static uint32_t s_ledNextMs  = 0u;

/* ================= ?????? ================= */

/**
 * @brief  SysTick 1ms ??:??????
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
 * @brief  EXTI0 ??:PA0(KEY1) ??,?? LED ????
 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & (1u << 0)) != 0u)
    {
        EXTI->PR = (1u << 0);                 /* ?????:? 1 ?? */

        if ((Millis() - g_ledKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_ledKeyLastMs = Millis();
            g_ledKeyFlag   = 1u;              /* ??????? */
        }
    }
}

/**
 * @brief  EXTI15_10 ??:PC13(KEY2) ??,?????
 */
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & (1u << 13)) != 0u)
    {
        EXTI->PR = (1u << 13);                /* ????? */

        if ((Millis() - g_beepKeyLastMs) >= KEY_DEBOUNCE_MS)
        {
            g_beepKeyLastMs = Millis();
            g_beepKeyFlag   = 1u;
        }
    }
}

/* ================= LED / ????? ================= */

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
 * @brief  ??????(? SysTick ????,?????)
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

/* =================  GPIO ???  ================= */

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

    /* PA8 ? CRH,? 0 ?:CNF=00, MODE=11 -> 0x3 */
    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

#if (BEEP_ON_LEVEL == 1u)
    GPIOA->BSRR = (BEEP_PIN_MASK << 16);
#else
    GPIOA->BSRR =  BEEP_PIN_MASK;
#endif
}

/**
 * @brief  ??? PA0 / PC13 ?????,??? EXTI0 / EXTI13 ?????
 */
static void KEY_EXTI_Init(void)
{
    /* 1. GPIO ?? + AFIO ?? */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    /* 2. PA0 / PC13 ????(???????????) */
    GPIOA->CRL &= ~(0x0Fu << 0u);
    GPIOA->CRL |=  (0x04u << 0u);                 /* CNF=01, MODE=00 */

    GPIOC->CRH &= ~(0x0Fu << ((13u - 8u) * 4u));
    GPIOC->CRH |=  (0x04u << ((13u - 8u) * 4u));

    /* 3. EXTI ?????:EXTI0 -> PA0,EXTI13 -> PC13 */
    AFIO->EXTICR[0] &= ~(0x000Fu << 0u);          /* ?0:?? A = 0x0 */
    AFIO->EXTICR[3] &= ~(0x000Fu << 4u);          /* ?13:? EXTICR4 ?? 1 ??? */
    AFIO->EXTICR[3] |=  (0x0002u << 4u);          /* ?? C = 0x2 */

    /* 4. EXTI ??:???0??13,?????,?????? */
    EXTI->IMR  |=  (1u << 0) | (1u << 13);
    EXTI->RTSR |=  (1u << 0) | (1u << 13);
    EXTI->FTSR &= ~((1u << 0) | (1u << 13));
    EXTI->PR    =  (1u << 0) | (1u << 13);

    /* 5. NVIC ?? EXTI0 ? EXTI15_10 ?? */
    NVIC_ENABLE_IRQ(EXTI0_IRQn);
    NVIC_ENABLE_IRQ(EXTI15_10_IRQn);
}

/* ================= ??? ================= */

int main(void)
{
    uint8_t beepOn = 0u;

    SystemInit();                            /* ???????(?? 72MHz) */
    SysTick_Config(SystemCoreClock / 1000u); /* 1ms SysTick ?? */

    LED_GPIO_Init();
    BEEP_GPIO_Init();
    KEY_EXTI_Init();

    LED_Cycle_Set(0u);      /* ??:?????,RGB ?? */
    BEEP_SetOn(beepOn);

    while (1)
    {
        /* ?????????(???) */
        LED_Task();

        /* ?? EXTI0 ???????:?? LED ???? */
        if (g_ledKeyFlag != 0u)
        {
            g_ledKeyFlag = 0u;
            LED_Cycle_Set(s_ledCycleOn == 0u ? 1u : 0u);
        }

        /* ?? EXTI13 ???????:????? */
        if (g_beepKeyFlag != 0u)
        {
            g_beepKeyFlag = 0u;
            beepOn = (beepOn == 0u) ? 1u : 0u;
            BEEP_SetOn(beepOn);
        }
    }
}

/********************************* END OF FILE ********************************/
