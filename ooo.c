/**
 * @file    main.c
 * @brief   STM32F103VET6 USART1 串口回响（Echo）
 * @target  Keil uVision5 (ARMCC / ARMCLANG)
 * @note    纯寄存器操作，不依赖标准外设库
 *
 * 硬件（野火指南者）：
 *   USART1_TX -> PA9  （接板载 CH340G 的 RXD）
 *   USART1_RX -> PA10 （接板载 CH340G 的 TXD）
 *   参数：115200bps, 8 数据位, 1 停止位, 无校验
 *
 * 工作方式：
 *   接收中断(RXNE)把收到的字节写入发送环形缓冲区，并使能发送中断(TXE)；
 *   发送中断逐字节把数据发回去。中断里不阻塞等待，主循环空闲。
 *   上电后先发送一行提示，之后进入回响状态。
 */

/* STM32F103VET6 属于大容量(HD)产品；若 Keil 工程已定义则不会重复定义 */
#ifndef STM32F10X_HD
#define STM32F10X_HD
#endif

#include "stm32f10x.h"

/* ================= 用户配置 ================= */

#define USART1_BAUD         115200u
#define TXBUF_SIZE          64u                 /* 发送环形缓冲区大小(字节) */

#define NVIC_ENABLE_IRQ(IRQn) \
    (NVIC->ISER[(uint32_t)(IRQn) >> 5] |= (1u << ((uint32_t)(IRQn) & 0x1Fu)))

/* ================= 发送环形缓冲区 ================= */

static volatile uint8_t  s_txBuf[TXBUF_SIZE];
static volatile uint16_t s_txHead = 0u;
static volatile uint16_t s_txTail = 0u;

/**
 * @brief  把一个字节放入发送缓冲区；缓冲区满则丢弃
 */
static void TXBUF_Put(uint8_t u8Data)
{
    uint16_t u16Next = (uint16_t)((s_txHead + 1u) % TXBUF_SIZE);

    if (u16Next != s_txTail)        /* 未满 */
    {
        s_txBuf[s_txHead] = u8Data;
        s_txHead = u16Next;
    }
}

/* ================= 阻塞发送（仅用于上电提示） ================= */

static void USART1_SendByte(uint8_t u8Data)
{
    while ((USART1->SR & USART_SR_TXE) == 0u)
    {
        /* 等待发送寄存器空 */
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

/* ================= 中断服务函数 ================= */

/**
 * @brief  USART1 中断：接收 -> 入队 -> 发送中断回显
 */
void USART1_IRQHandler(void)
{
    uint8_t  u8Data;
    uint32_t u32Sr;

    u32Sr = USART1->SR;

    /* 接收完成 或 溢出错误：都要读 DR 清标志 */
    if ((u32Sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u)
    {
        u8Data = (uint8_t)(USART1->DR & 0xFFu);  /* 读 DR 同时清 RXNE/ORE */
        TXBUF_Put(u8Data);                       /* 收到什么就回什么 */
        USART1->CR1 |= USART_CR1_TXEIE;          /* 打开发送中断 */
    }

    /* 发送寄存器空：从缓冲区取数据发出去 */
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
            USART1->CR1 &= (uint16_t)~USART_CR1_TXEIE;  /* 发完关闭发送中断 */
        }
    }
}

/* ================= USART1 初始化 ================= */

static void USART1_Init(void)
{
    /* 1. 时钟：GPIOA、USART1 都在 APB2 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* 2. PA9(TX)：复用推挽输出；PA10(RX)：浮空输入
     *    CRH 每引脚 4bit：PA9 -> 字段1(bit4~7)，PA10 -> 字段2(bit8~11)
     *    TX: CNF=10, MODE=11 -> 0xB
     *    RX: CNF=01, MODE=00 -> 0x4
     */
    GPIOA->CRH &= ~(0x0Fu << 4u);
    GPIOA->CRH |=  (0x0Bu << 4u);
    GPIOA->CRH &= ~(0x0Fu << 8u);
    GPIOA->CRH |=  (0x04u << 8u);

    /* 3. 波特率：PCLK2 = 72MHz（SystemInit 默认 APB2 不分频）
     *    USARTDIV = 72000000 / 115200 = 625 = 0x271
     */
    USART1->BRR = (uint16_t)(SystemCoreClock / USART1_BAUD);

    /* 4. 使能 USART、发送、接收、接收中断；8N1 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    USART1->CR2 = 0u;
    USART1->CR3 = 0u;

    /* 5. NVIC 使能 USART1 中断（IRQn=37） */
    NVIC_ENABLE_IRQ(USART1_IRQn);
}

/* ================= 主函数 ================= */

int main(void)
{
    SystemInit();       /* 系统时钟初始化（通常 72MHz） */

    USART1_Init();

    USART1_SendString("USART1 Echo Ready, baud=115200\r\n");

    /* 之后所有工作都在中断里完成：收到什么就回什么 */
    while (1)
    {
    }
}

/********************************* END OF FILE ********************************/

