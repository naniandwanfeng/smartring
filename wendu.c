#ifndef __DHT11_USART1_H
#define __DHT11_USART1_H

#include "stm32f10x.h"
#include <stdio.h>

/*==================================================================
 * 野火指南者 STM32F103VET6 —— DHT11 温湿度采集 + 串口打印
 * 本工程以 .h 为主要驱动文件：延时 / 串口 / DHT11 全部实现均在此，
 * .c 文件只保留 main 入口，包含本头文件后直接调用即可。
 *
 * 硬件连接：
 *   DHT11 VCC(+) -> 3.3V
 *   DHT11 GND(-) -> GND
 *   DHT11 DATA(out) -> PE6  （即用户所说 "E6"）
 *   串口 USART1：PA9=TX / PA10=RX，经板载 CH340 到 USB
 *   若裸 4 脚 DHT11 飞线，DATA 与 3.3V 间需补 4.7K 上拉（板载接口已带上拉）
 *==================================================================*/

/*---------------- DHT11 数据结构 ----------------*/
typedef struct
{
    uint8_t humi_int;    /* 湿度整数 %RH */
    uint8_t humi_dec;    /* 湿度小数（DHT11 一般为 0） */
    uint8_t temp_int;    /* 温度整数 ℃ */
    uint8_t temp_dec;    /* 温度小数（DHT11 一般为 0） */
    uint8_t temp_sign;   /* 温度符号：0=正 1=负 */
} DHT11_Data_TypeDef;

/*********************** 一、SysTick 精确延时 ***********************/
/* 时钟源 HCLK/8 = 9MHz，1us = 9 滴答 */
static uint32_t fac_us = 0;

static void Delay_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    fac_us = SystemCoreClock / 8000000;        /* 72MHz 时为 9 */
    SysTick->LOAD = 0x00FFFFFF;
    SysTick->VAL  = 0;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;  /* 使能计数器，不开中断 */
}

static void Delay_us(uint32_t nus)
{
    uint32_t ticks, told, tnow, tcnt = 0;
    uint32_t reload = SysTick->LOAD;

    ticks = nus * fac_us;
    told  = SysTick->VAL;
    while (1)
    {
        tnow = SysTick->VAL;
        if (tnow != told)
        {
            if (tnow < told) tcnt += told - tnow;
            else             tcnt += reload - tnow + told;
            told = tnow;
            if (tcnt >= ticks) break;
        }
    }
}

static void Delay_ms(uint16_t nms)
{
    while (nms--)
    {
        Delay_us(1000);
    }
}

/*********************** 二、USART1 串口 + printf *******************/
static void USART1_Config(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    /* PA9  USART1_TX -> 复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 USART1_RX -> 浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/* printf 重定向到 USART1（工程需勾选 Use MicroLIB） */
int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint8_t)ch);
    return ch;
}

/*********************** 三、DHT11 单总线驱动（PE6） ******************/
#define DHT11_GPIO_PORT   GPIOE
#define DHT11_GPIO_PIN    GPIO_Pin_6
#define DHT11_GPIO_CLK    RCC_APB2Periph_GPIOE

#define DHT11_IO_OUT()    DHT11_Mode(GPIO_Mode_Out_PP)
#define DHT11_IO_IN()     DHT11_Mode(GPIO_Mode_IN_FLOATING)
#define DHT11_DQ_HIGH()   GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_DQ_LOW()    GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_DQ_READ()   GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)

static void DHT11_Mode(GPIOMode_TypeDef mode)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin   = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = mode;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

/* 起始信号：拉低 20ms，释放 20us */
static void DHT11_Start(void)
{
    DHT11_IO_OUT();
    DHT11_DQ_LOW();
    Delay_ms(20);
    DHT11_IO_IN();            /* 切输入由上拉拉高，避免推挽抢总线 */
    Delay_us(20);             /* Tgo: 10~35us */
}

/* 应答：先低 83us 再高 87us。0=成功 */
static uint8_t DHT11_Check(void)
{
    uint16_t timeout = 0;

    while (DHT11_DQ_READ() == 1)          /* 等传感器拉低 */
    {
        if (++timeout >= 100) return 1;
        Delay_us(1);
    }
    timeout = 0;
    while (DHT11_DQ_READ() == 0)          /* 等应答低结束 */
    {
        if (++timeout >= 100) return 1;
        Delay_us(1);
    }
    return 0;
}

/* 读 1 位：起始低约 54us，随后高 24us=0 / 71us=1 */
static uint8_t DHT11_ReadBit(void)
{
    uint16_t timeout = 0;
    uint8_t bit = 0;

    while (DHT11_DQ_READ() == 1)          /* 等数据位起始低电平 */
    {
        if (++timeout >= 100) return 0;
        Delay_us(1);
    }
    timeout = 0;
    while (DHT11_DQ_READ() == 0)          /* 等低电平结束 */
    {
        if (++timeout >= 100) return 0;
        Delay_us(1);
    }

    Delay_us(40);                         /* 高电平 24/71us，延时 40us 采样区分 */
    if (DHT11_DQ_READ() == 1) bit = 1;
    return bit;
}

static uint8_t DHT11_ReadByte(void)
{
    uint8_t i, byte = 0;
    for (i = 0; i < 8; i++)
    {
        byte <<= 1;
        byte |= DHT11_ReadBit();
    }
    return byte;
}

static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);
    DHT11_IO_IN();
    DHT11_DQ_HIGH();
    Delay_ms(2000);                        /* 上电稳定 >=2s */
}

/* 返回：0=成功 1=无响应 2=校验失败 */
static uint8_t DHT11_ReadData(DHT11_Data_TypeDef *data)
{
    uint8_t buf[5];
    uint8_t i;

    DHT11_Start();
    if (DHT11_Check() != 0) return 1;

    for (i = 0; i < 5; i++)
    {
        buf[i] = DHT11_ReadByte();
    }

    if ((buf[0] + buf[1] + buf[2] + buf[3]) != buf[4]) return 2;

    data->humi_int  = buf[0];
    data->humi_dec  = buf[1];
    data->temp_int  = buf[2];
    data->temp_sign = (buf[3] & 0x80) ? 1 : 0;
    data->temp_dec  = buf[3] & 0x7F;
    return 0;
}

#endif /* __DHT11_USART1_H */
