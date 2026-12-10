/**
 * @file    main.c
 * @brief   STM32F103VET6:PA0(KEY1) ???? LED,PC13(KEY2) ???????
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    ??????,????????
 *
 * ??????(????????):
 *   PA0  -> KEY1(???? = ???,?? = ???,??????)
 *   PC13 -> KEY2(???? = ???,?? = ???,??????)
 *   PB0 / PB1 / PB5 -> RGB LED ? R / G / B(??,?????)
 *   PA8             -> ???(????)
 *
 * ????:
 *   ??? KEY1,LED ????? / ???(??????????????????,
 *   ??????);??? KEY2,???? / ??????
 *   ??? 20ms ????,???????????????
 *   LED ?????????????,????????????
 */

/* STM32F103VET6 ?????(HD)??;? Keil ???????????? */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= ???? ================= */

/* ??????:
 *   1 = ????:???????(??????)
 *   0 = ????:?????,?????
 */
#define KEY_CTRL_MODE       1u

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

/* ?? */
#define KEY1_PORT           GPIOA
#define KEY1_MASK           (1u << 0)       /* PA0 */
#define KEY2_PORT           GPIOC
#define KEY2_MASK           (1u << 13)      /* PC13 */

/* LED */
#define LED_R_MASK          (1u << 0)       /* PB0 */
#define LED_G_MASK          (1u << 1)       /* PB1 */
#define LED_B_MASK          (1u << 5)       /* PB5 */
#define LED_MASK_ALL        (LED_R_MASK | LED_G_MASK | LED_B_MASK)

/* ??? */
#define BEEP_PIN_MASK       (1u << 8)       /* PA8 */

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

static uint32_t Millis(void)
{
    return g_u32Tick;
}

/* ================= LED / ????? ================= */

/**
 * @brief  ???? LED ????/??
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
 * @brief  ?? RGB ????,u8RgbBits: bit2=R, bit1=G, bit0=B
 */
static void LED_SetColor(uint8_t u8RgbBits)
{
    LED_SetOne(LED_R_MASK, (u8RgbBits & 0x04u) ? 1u : 0u);
    LED_SetOne(LED_G_MASK, (u8RgbBits & 0x02u) ? 1u : 0u);
    LED_SetOne(LED_B_MASK, (u8RgbBits & 0x01u) ? 1u : 0u);
}

/**
 * @brief  RGB ??????
 */
static void LED_AllOff(void)
{
#if (LED_ON_LEVEL == 1u)
    GPIOB->BSRR = (LED_MASK_ALL << 16);
#else
    GPIOB->BSRR =  LED_MASK_ALL;
#endif
}

/* ?????? */
static uint8_t  s_ledCycleOn = 0u;      /* 1 = ?????? */
static uint8_t  s_ledIndex   = 0u;
static uint32_t s_ledNextMs  = 0u;

/**
 * @brief  ??/?? LED ????
 */
static void LED_Cycle_Set(uint8_t u8On)
{
    s_ledCycleOn = u8On;
    if (u8On)
    {
        s_ledIndex  = 0u;
        s_ledNextMs = Millis();
        LED_SetColor(SevenColorBits[0]);    /* ????? */
    }
    else
    {
        LED_AllOff();
    }
}

/**
 * @brief  LED ??????(???,?????)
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
 * @brief  ??????/?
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
 * @brief  ??? PB0/PB1/PB5 ????,????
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
    GPIOB->BSRR = (LED_MASK_ALL << 16);     /* ?? */
#else
    GPIOB->BSRR =  LED_MASK_ALL;            /* ?? */
#endif
}

/**
 * @brief  ??? PA8 ????,???????
 */
static void BEEP_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;

    /* PA8 ? CRH ?,????? 4bit:CNF=00, MODE=11 -> 0x3 */
    GPIOA->CRH &= ~(0x0Fu << 0u);
    GPIOA->CRH |=  (0x03u << 0u);

#if (BEEP_ON_LEVEL == 1u)
    GPIOA->BSRR = (BEEP_PIN_MASK << 16);    /* ???? */
#else
    GPIOA->BSRR =  BEEP_PIN_MASK;
#endif
}

/* ================= ??????? ================= */

typedef struct
{
    GPIO_TypeDef *port;
    uint32_t      pinMask;
    uint8_t       stable;       /* ????????:1=?? */
    uint8_t       lastRaw;      /* ????????????? */
    uint8_t       pressEvent;   /* ?????,?????? */
    uint32_t      changeMs;     /* ?????? */
} KeyCtrl_t;

static KeyCtrl_t s_keyLed  = { KEY1_PORT, KEY1_MASK, 0u, 0u, 0u, 0u };
static KeyCtrl_t s_keyBeep = { KEY2_PORT, KEY2_MASK, 0u, 0u, 0u, 0u };

/**
 * @brief  ??? PA0?PC13 ?????(???????????)
 */
static void KEY_GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN;

    /* PA0 ? CRL:CNF=01, MODE=00 -> 0x4,???? */
    GPIOA->CRL &= ~(0x0Fu << 0u);
    GPIOA->CRL |=  (0x04u << 0u);

    /* PC13 ? CRH:CNF=01, MODE=00 -> 0x4,???? */
    GPIOC->CRH &= ~(0x0Fu << ((13u - 8u) * 4u));
    GPIOC->CRH |=  (0x04u << ((13u - 8u) * 4u));
}

/**
 * @brief  ??????(?? + ?????)
 */
static void Key_Update(KeyCtrl_t *pKey)
{
    uint8_t  raw;
    uint32_t now;

    raw = ((pKey->port->IDR & pKey->pinMask) != 0u) ? 1u : 0u;
#if (KEY_ON_LEVEL == 0u)
    raw = (raw == 0u) ? 1u : 0u;    /* ???????? */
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
                pKey->pressEvent = 1u;      /* ?????? */
            }
        }
    }
}

/* ================= ??? ================= */

int main(void)
{
    uint8_t beepOn = 0u;

    SystemInit();                            /* ???????(?? 72MHz) */
    SysTick_Config(SystemCoreClock / 1000u); /* 1ms SysTick ?? */

    LED_GPIO_Init();
    BEEP_GPIO_Init();
    KEY_GPIO_Init();

    LED_Cycle_Set(0u);      /* ??:LED ??????,???? */
    BEEP_SetOn(beepOn);

    while (1)
    {
        Key_Update(&s_keyLed);
        Key_Update(&s_keyBeep);
        LED_Task();         /* ?????????,????????? */

        /* KEY1(PA0) ?? LED ????? / ? */
        if (s_keyLed.pressEvent != 0u)
        {
            s_keyLed.pressEvent = 0u;
#if (KEY_CTRL_MODE == 1u)
            LED_Cycle_Set(s_ledCycleOn == 0u ? 1u : 0u);  /* ????:????? */
#else
            LED_Cycle_Set(1u);                            /* ????:??? */
#endif
        }
#if (KEY_CTRL_MODE == 0u)
        else if (s_keyLed.stable == 0u)
        {
            LED_Cycle_Set(0u);                            /* ????:???? */
        }
#endif

        /* KEY2(PC13) ????? */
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
