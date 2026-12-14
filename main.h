/**
 * @file    main.h
 * @brief   STM32F103VET6（野火指南者）寄存器定义 + 串口回响用户配置
 *
 * 串口回响：PC 发什么，单片机原样发回什么（Echo）。
 * 硬件连接（野火指南者，改板子时改第 2 节宏即可）：
 *   USART1_TX -> PA9
 *   USART1_RX -> PA10
 *   板载 USB 转串口（CH340/PL2303）已连接到 PA9/PA10，接 USB 线即可。
 *
 * 实现：USART1 接收中断（RXNE），收到 1 字节立刻回发，不依赖标准库/HAL。
 * 用法：Keil 新建 STM32F103VET6 工程，把 main.c + main.h 加入，用 IDE 自带启动文件。
 */
#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>

/* ============================================================
 * 1. 寄存器定义（STM32F103xE）
 * ============================================================ */
#define PERIPH_BASE         0x40000000UL
#define APB2PERIPH_BASE     (PERIPH_BASE  + 0x00010000UL)
#define AHBPERIPH_BASE      (PERIPH_BASE  + 0x00020000UL)

#define RCC_BASE            (AHBPERIPH_BASE  + 0x00001000UL)  /* 0x40021000 */
#define GPIOA_BASE          (APB2PERIPH_BASE + 0x00000800UL)  /* 0x40010800 */
#define USART1_BASE         (APB2PERIPH_BASE + 0x00003800UL)  /* 0x40013800 */
#define NVIC_BASE           0xE000E100UL
#define SYSTICK_BASE        0xE000E010UL

typedef struct {
    volatile uint32_t CR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t APB2RSTR;
    volatile uint32_t APB1RSTR;
    volatile uint32_t AHBENR;
    volatile uint32_t APB2ENR;
    volatile uint32_t APB1ENR;
    volatile uint32_t BDCR;
    volatile uint32_t CSR;
} RCC_TypeDef;
#define RCC  ((RCC_TypeDef *)RCC_BASE)

typedef struct {
    volatile uint32_t CRL;   /* pin0~7  */
    volatile uint32_t CRH;   /* pin8~15 */
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
    volatile uint32_t LCKR;
} GPIO_TypeDef;
#define GPIOA  ((GPIO_TypeDef *)GPIOA_BASE)

/** USART1 寄存器（偏移按 F1 系列） */
typedef struct {
    volatile uint32_t SR;    /* 0x00 状态寄存器 */
    volatile uint32_t DR;    /* 0x04 数据寄存器 */
    volatile uint32_t BRR;   /* 0x08 波特率寄存器 */
    volatile uint32_t CR1;   /* 0x0C 控制寄存器1 */
    volatile uint32_t CR2;   /* 0x10 控制寄存器2 */
    volatile uint32_t CR3;   /* 0x14 控制寄存器3 */
    volatile uint32_t GTPR;  /* 0x18 */
} USART_TypeDef;
#define USART1  ((USART_TypeDef *)USART1_BASE)

/** NVIC：仅取 ISER（中断使能），USART1 中断号 37 -> ISER[1] bit5 */
typedef struct {
    volatile uint32_t ISER[2];        /* 0xE000E100 */
} NVIC_TypeDef;
#define NVIC  ((NVIC_TypeDef *)NVIC_BASE)

/** SysTick：用于 1ms 时基（查询 COUNTFLAG，不产生中断） */
typedef struct {
    volatile uint32_t CTRL;   /* 0x00 控制状态寄存器 */
    volatile uint32_t LOAD;   /* 0x04 重装载寄存器 */
    volatile uint32_t VAL;    /* 0x08 当前值寄存器 */
    volatile uint32_t CALIB;  /* 0x0C 校准寄存器 */
} SysTick_TypeDef;
#define SysTick  ((SysTick_TypeDef *)SYSTICK_BASE)

/* 系统时钟由 Keil 工程的 system_stm32f10x.c 提供（通常 72MHz） */
extern uint32_t SystemCoreClock;

/* ============================================================
 * 2. 用户配置区（按你的板子修改这里）
 * ============================================================ */
/* 串口波特率：固定 115200，串口助手也要设成 115200-8-N-1（8数据位/1停止位/无校验）。
 * BRR 由 main.c 按当前系统时钟自动计算：
 *   72MHz -> BRR = 72000000/115200 = 625 = 0x271
 *   若实际时钟不同，BRR 会自动跟着变，本宏无需改。 */
#define ECHO_BAUD           115200UL

/* 一串字符的"结束"判定：距最后一个字符空闲超过该毫秒数，就回显最后那个字符。
 * 用于"手动发送按钮"场景：点一次发送、停顿一下即回显末字符，无需结束符。
 * 若一次发出 "HELLO"（5 字符紧挨着），停顿超过 50ms 后只回显 'O'。
 * 想改判定快慢，改这个值即可（太小可能拆成多次，太大回显延迟明显）。 */
#define ECHO_IDLE_MS        50U

/* USART1 -> GPIOA */
#define ECHO_TX_PORT_BASE   GPIOA_BASE
#define ECHO_TX_PIN         9U          /* PA9  = USART1_TX */
#define ECHO_RX_PIN         10U         /* PA10 = USART1_RX */

/* USART1 中断：IRQ37 -> ISER[1] 的 bit(37-32)=5 */
#define ECHO_USART_IRQ_INDEX 1U
#define ECHO_USART_IRQ_BIT   5U

#endif /* __MAIN_H */
