/**
 * @file    main.h
 * @brief   STM32F103VET6（野火指南者）寄存器定义 + 串口命令控制配置
 *
 * 功能：USART1 接收命令，SysTick 精准 1ms 时基，500ms 空闲判定命令结束：
 *        '1' -> 七色灯亮；'2' -> 蜂鸣器响；'0' -> 全部关闭。
 *
 * 硬件连接（野火指南者，接线不同请改第 2 节宏）：
 *   USART1_TX -> PA9, USART1_RX -> PA10（板载 USB 转串口已连接）
 *   七色灯 RGB -> PB0(R)/PB1(G)/PB5(B)，低电平点亮
 *   蜂鸣器     -> PB8，低电平响
 *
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
#define GPIOB_BASE          (APB2PERIPH_BASE + 0x00000C00UL)  /* 0x40010C00 */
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
#define GPIOB  ((GPIO_TypeDef *)GPIOB_BASE)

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

/** SysTick：1ms 中断时基（TICKINT），替代原查询式延时 */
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
/* 串口波特率：115200，串口助手设 115200-8-N-1，BRR 自动按系统时钟计算 */
#define ECHO_BAUD           115200UL

/* 命令"反应时间"：停止发送超过该毫秒数即执行最后收到的命令（500ms） */
#define CMD_IDLE_MS         500U

/* USART1 -> GPIOA */
#define ECHO_TX_PIN         9U          /* PA9  = USART1_TX */
#define ECHO_RX_PIN         10U         /* PA10 = USART1_RX */

/* 七色灯 RGB -> GPIOB（野火指南者：R=PB0, G=PB1, B=PB5，低电平点亮） */
#define RGB_PORT            GPIOB
#define LED_R_PIN           0U
#define LED_G_PIN           1U
#define LED_B_PIN           5U
#define RGB_ON_LEVEL        0U          /* 0=低电平点亮；若你的灯高电平亮改为 1 */

/* 蜂鸣器 -> GPIOB（野火指南者：PB8，低电平响） */
#define BEEP_PORT           GPIOB
#define BEEP_PIN            8U
#define BEEP_ON_LEVEL       0U          /* 0=低电平响；若高电平响改为 1 */

/* USART1 中断：IRQ37 -> ISER[1] 的 bit(37-32)=5 */
#define ECHO_USART_IRQ_INDEX 1U
#define ECHO_USART_IRQ_BIT   5U

#endif /* __MAIN_H */
