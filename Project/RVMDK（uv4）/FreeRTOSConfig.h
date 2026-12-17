/* FreeRTOSConfig.h - STM32F103VET6 / ARMCC 5 / FreeRTOS 11.3.1 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* SystemCoreClock is defined in Libraries/CMSIS/system_stm32f10x.c (72MHz). */
extern uint32_t SystemCoreClock;

/* ---------- Clock / tick ---------- */
#define configCPU_CLOCK_HZ                  ( SystemCoreClock )
#define configTICK_RATE_HZ                  1000UL
#define configTICK_TYPE_WIDTH_IN_BITS       TICK_TYPE_WIDTH_32_BITS
#define configUSE_TICKLESS_IDLE             0

/* ---------- Scheduler ---------- */
#define configUSE_PREEMPTION                1
#define configUSE_TIME_SLICING              1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configMAX_PRIORITIES                5
#define configMINIMAL_STACK_SIZE            128
#define configMAX_TASK_NAME_LEN             16
#define configIDLE_SHOULD_YIELD             1
#define configUSE_TASK_NOTIFICATIONS        1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 1
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0
#define configENABLE_BACKWARD_COMPATIBILITY 0

/* ---------- Memory ---------- */
#define configSUPPORT_STATIC_ALLOCATION     0
#define configSUPPORT_DYNAMIC_ALLOCATION    1
#define configTOTAL_HEAP_SIZE               ( 12U * 1024U )
#define configHEAP_CLEAR_MEMORY_ON_FREE     0
#define configSTACK_DEPTH_TYPE              size_t
#define configMESSAGE_BUFFER_LENGTH_TYPE    size_t

/* ---------- Optional features ---------- */
#define configUSE_MUTEXES                   1
#define configUSE_RECURSIVE_MUTEXES         0
#define configUSE_COUNTING_SEMAPHORES       0
#define configUSE_QUEUE_SETS                0
#define configUSE_APPLICATION_TASK_TAG      0
#define configUSE_TRACE_FACILITY            0
#define configUSE_STATS_FORMATTING_FUNCTIONS 0
#define configQUEUE_REGISTRY_SIZE           0
#define configUSE_NEWLIB_REENTRANT          0
#define configUSE_POSIX_ERRNO                0

/* ---------- Software timers ---------- */
#define configUSE_TIMERS                    1
#define configTIMER_TASK_PRIORITY           2
#define configTIMER_QUEUE_LENGTH            10
#define configTIMER_TASK_STACK_DEPTH        128

/* ---------- Hooks ---------- */
#define configUSE_IDLE_HOOK                 0
#define configUSE_TICK_HOOK                 0
#define configUSE_DAEMON_TASK_STARTUP_HOOK  0
#define configCHECK_FOR_STACK_OVERFLOW      2

/* ---------- Cortex-M3 interrupt priorities ----------
 * 4 priority bits are implemented on STM32F103.
 * USART1 is set to priority 5, so it may safely call FreeRTOS API.
 */
#define configPRIO_BITS                              4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY      0x0F
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 0x05
/* Literal values keep ARMCC inline assembly happy (no U suffix / macro math). */
#define configKERNEL_INTERRUPT_PRIORITY              0xF0
#define configMAX_SYSCALL_INTERRUPT_PRIORITY         0x50

/* Map the FreeRTOS port handlers to the names used by startup_stm32f10x_hd.s. */
#define vPortSVCHandler        SVC_Handler
#define xPortPendSVHandler     PendSV_Handler
#define xPortSysTickHandler    SysTick_Handler

/* Assert: halt on failure so the problem is visible when debugging. */
#define configASSERT( x )       do { if ( ( x ) == 0 ) { for ( ;; ); } } while ( 0 )

/* Functions used by this application. */
#define INCLUDE_vTaskDelay              1
#define INCLUDE_vTaskDelete             1
#define INCLUDE_xTaskGetTickCount       1
#define INCLUDE_xTaskGetSchedulerState  1
#define INCLUDE_vTaskSuspend            1

#endif /* FREERTOS_CONFIG_H */
