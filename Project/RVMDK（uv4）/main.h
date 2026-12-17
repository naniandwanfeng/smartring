/**
 * @file    main.h
 * @brief   Register definitions + user config for STM32F103VET6
 *
 * USART1 command control with SysTick 1ms time base, 500ms idle detection:
 *   '1' -> RGB LED on; '2' -> buzzer on; '0' -> all off.
 * DHT11 temperature/humidity sensor on PE6, printed to USART1 every 2s.
 *
 * Hardware (Fire "zhinan zhe" board; edit section 2 if your wiring differs):
 *   USART1_TX -> PA9, USART1_RX -> PA10
 *   RGB LED   -> PB0(R)/PB1(G)/PB5(B), active low
 *   Buzzer    -> PA8, active high
 *   DHT11     -> PE6 (VCC 3.3V, GND, DATA PE6 with pull-up)
 */
#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>

/* ============================================================
 * 1. Register definitions (STM32F103xE)
 * ============================================================ */
#define PERIPH_BASE         0x40000000UL
#define APB2PERIPH_BASE     (PERIPH_BASE  + 0x00010000UL)
#define AHBPERIPH_BASE      (PERIPH_BASE  + 0x00020000UL)

#define RCC_BASE            (AHBPERIPH_BASE  + 0x00001000UL)  /* 0x40021000 */
#define GPIOA_BASE          (APB2PERIPH_BASE + 0x00000800UL)  /* 0x40010800 */
#define GPIOB_BASE          (APB2PERIPH_BASE + 0x00000C00UL)  /* 0x40010C00 */
#define GPIOE_BASE          (APB2PERIPH_BASE + 0x00001800UL)  /* 0x40011800 = GPIOE (0x40011000 is GPIOC) */
#define USART1_BASE         (APB2PERIPH_BASE + 0x00003800UL)  /* 0x40013800 */
#define NVIC_BASE           0xE000E100UL
#define SYSTICK_BASE        0xE000E010UL
#define DWT_BASE            0xE0001000UL
#define DEMCR_ADDR          0xE000EDFCUL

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
#define GPIOE  ((GPIO_TypeDef *)GPIOE_BASE)

typedef struct {
    volatile uint32_t SR;    /* 0x00 status register */
    volatile uint32_t DR;    /* 0x04 data register */
    volatile uint32_t BRR;   /* 0x08 baud rate register */
    volatile uint32_t CR1;   /* 0x0C control register 1 */
    volatile uint32_t CR2;   /* 0x10 control register 2 */
    volatile uint32_t CR3;   /* 0x14 control register 3 */
    volatile uint32_t GTPR;  /* 0x18 */
} USART_TypeDef;
#define USART1  ((USART_TypeDef *)USART1_BASE)

/* NVIC: only ISER is needed. USART1 IRQ=37 -> ISER[1] bit5 */
typedef struct {
    volatile uint32_t ISER[2];        /* 0xE000E100 */
} NVIC_TypeDef;
#define NVIC  ((NVIC_TypeDef *)NVIC_BASE)

/* Interrupt priority registers: 0xE000E400, one byte per IRQ.
 * IRQ37 = USART1. STM32F103 implements the upper 4 bits as priority. */
#define NVIC_IP_BASE  0xE000E400UL
typedef struct {
    volatile uint8_t IP[240];
} NVIC_IP_TypeDef;
#define NVIC_IP  ((NVIC_IP_TypeDef *)NVIC_IP_BASE)

/* SysTick: 1ms interrupt time base */
typedef struct {
    volatile uint32_t CTRL;   /* 0x00 control/status */
    volatile uint32_t LOAD;   /* 0x04 reload */
    volatile uint32_t VAL;    /* 0x08 current value */
    volatile uint32_t CALIB;  /* 0x0C calibration */
} SysTick_TypeDef;
#define SysTick  ((SysTick_TypeDef *)SYSTICK_BASE)

/* DWT cycle counter: microsecond delay without touching SysTick */
typedef struct {
    volatile uint32_t CTRL;    /* 0x00, bit0 = CYCCNTENA */
    volatile uint32_t CYCCNT;  /* 0x04 */
} DWT_TypeDef;
#define DWT        ((DWT_TypeDef *)DWT_BASE)
#define DEMCR      (*(volatile uint32_t *)DEMCR_ADDR)

/* System clock provided by system_stm32f10x.c (typically 72MHz) */
extern uint32_t SystemCoreClock;

/* ============================================================
 * 2. User config (edit for your board)
 * ============================================================ */
#define ECHO_BAUD           115200UL

/* Response time: execute the last command after this idle time (ms) */
#define CMD_IDLE_MS         500U

/* USART1 -> GPIOA */
#define ECHO_TX_PIN         9U          /* PA9  = USART1_TX */
#define ECHO_RX_PIN         10U         /* PA10 = USART1_RX */

/* RGB LED -> GPIOB (Fire board: R=PB0, G=PB1, B=PB5, active low) */
#define RGB_PORT            GPIOB
#define LED_R_PIN           0U
#define LED_G_PIN           1U
#define LED_B_PIN           5U
#define RGB_ON_LEVEL        0U          /* 0=active low; set 1 if active high */

/* Buzzer -> GPIOA PA8, active HIGH (confirmed from your abc.c / chuankou.c / ck.c) */
#define BEEP_PORT           GPIOA
#define BEEP_PIN            8U          /* PA8 */
#define BEEP_ON_LEVEL       1U          /* 1=active high; 0=active low */

/* DHT11 -> GPIOE PE6 (DATA). Change these if your wiring differs. */
#define DHT_PORT            GPIOE
#define DHT_PIN             6U          /* PE6 */
#define DHT_APB2EN_BIT      6U          /* IOPEEN in RCC->APB2ENR */
#define DHT_REPORT_MS       2000U       /* print interval */

/* USART1 IRQ37 -> ISER[1] bit(37-32)=5 */
#define ECHO_USART_IRQ_INDEX 1U
#define ECHO_USART_IRQ_BIT   5U

#endif /* __MAIN_H */
