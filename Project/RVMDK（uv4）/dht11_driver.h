#ifndef __DHT11_DRIVER_H
#define __DHT11_DRIVER_H

#include "stm32f10x.h"
#include <stdio.h>

/*==================================================================
 * STM32F103VET6 (Fire ZhinanZhe) - DHT11 + USART1
 * Main driver header.
 *   DHT11 VCC  -> 3.3V
 *   DHT11 GND  -> GND
 *   DHT11 DATA -> PE6
 *   USART1 TX=PA9  RX=PA10  (on-board CH340 -> USB)
 *   Serial: 115200, 8N1
 *==================================================================*/

typedef struct
{
    uint8_t rh_int;      /* humidity integer, %RH */
    uint8_t rh_dec;      /* humidity decimal */
    uint8_t t_int;       /* temperature integer, degC */
    uint8_t t_dec;       /* temperature decimal */
    uint8_t t_neg;       /* 0 = positive, 1 = negative */
} DHT11_Data;

/* ---------------- delay ---------------- */
static uint32_t dht_fac_us = 0;

static void DLY_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    dht_fac_us = SystemCoreClock / 8000000;
    SysTick->LOAD = 0x00FFFFFF;
    SysTick->VAL  = 0;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}

static void DLY_us(uint32_t us)
{
    uint32_t ticks, told, tnow, cnt = 0;
    uint32_t reload = SysTick->LOAD;
    ticks = us * dht_fac_us;
    told  = SysTick->VAL;
    for (;;)
    {
        tnow = SysTick->VAL;
        if (tnow != told)
        {
            if (tnow < told) cnt += told - tnow;
            else             cnt += reload - tnow + told;
            told = tnow;
            if (cnt >= ticks) break;
        }
    }
}

static void DLY_ms(uint16_t ms)
{
    while (ms--)
    {
        DLY_us(1000);
    }
}

/* ---------------- USART1 + printf ---------------- */
static void UART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_Cmd(USART1, ENABLE);
}

int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint8_t)ch);
    return ch;
}

/* ---------------- DHT11 on PE6 ---------------- */
#define DHT_PORT   GPIOE
#define DHT_PIN    GPIO_Pin_6
#define DHT_CLK    RCC_APB2Periph_GPIOE

#define DHT_OUT()  DHT_Mode(GPIO_Mode_Out_PP)
#define DHT_IN()   DHT_Mode(GPIO_Mode_IN_FLOATING)
#define DHT_SET()  GPIO_SetBits(DHT_PORT, DHT_PIN)
#define DHT_CLR()  GPIO_ResetBits(DHT_PORT, DHT_PIN)
#define DHT_READ() GPIO_ReadInputDataBit(DHT_PORT, DHT_PIN)

static void DHT_Mode(GPIOMode_TypeDef m)
{
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = DHT_PIN;
    gpio.GPIO_Mode  = m;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT_PORT, &gpio);
}

static void DHT_Start(void)
{
    DHT_OUT();
    DHT_CLR();
    DLY_ms(20);
    DHT_IN();
    DLY_us(20);
}

static uint8_t DHT_WaitLow(uint16_t limit)
{
    uint16_t t = 0;
    while (DHT_READ() == 0)
    {
        if (++t >= limit) return 1;
        DLY_us(1);
    }
    return 0;
}

static uint8_t DHT_WaitHigh(uint16_t limit)
{
    uint16_t t = 0;
    while (DHT_READ() == 1)
    {
        if (++t >= limit) return 1;
        DLY_us(1);
    }
    return 0;
}

/* 0 = ok, 1 = no response */
static uint8_t DHT_Check(void)
{
    if (DHT_WaitLow(100))  return 1;
    if (DHT_WaitHigh(100)) return 1;
    return 0;
}

static uint8_t DHT_Bit(void)
{
    if (DHT_WaitLow(100))  return 0;
    if (DHT_WaitHigh(100)) return 0;
    DLY_us(40);
    return DHT_READ() ? 1 : 0;
}

static uint8_t DHT_Byte(void)
{
    uint8_t i, b = 0;
    for (i = 0; i < 8; i++)
    {
        b <<= 1;
        b |= DHT_Bit();
    }
    return b;
}

static void DHT_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT_CLK, ENABLE);
    DHT_IN();
    DHT_SET();
    DLY_ms(2000);
}

/* 0 = ok, 1 = no response, 2 = checksum error */
static uint8_t DHT_Read(DHT11_Data *d)
{
    uint8_t b[5];
    uint8_t i;

    DHT_Start();
    if (DHT_Check() != 0) return 1;

    for (i = 0; i < 5; i++)
    {
        b[i] = DHT_Byte();
    }

    if ((b[0] + b[1] + b[2] + b[3]) != b[4]) return 2;

    d->rh_int = b[0];
    d->rh_dec = b[1];
    d->t_int  = b[2];
    d->t_neg  = (b[3] & 0x80) ? 1 : 0;
    d->t_dec  = b[3] & 0x7F;
    return 0;
}

#endif
