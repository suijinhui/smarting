/**
  ******************************************************************************
  * @file    FreeRTOSConfig.h
  * @brief   FreeRTOS v9.0.0 内核配置（STM32F103ZE / 野火指南者 / ARMCC 5.05）
  *
  * 关键约定：
  *   - 系统时钟 72MHz，SysTick 作为 FreeRTOS 时基，1 tick = 1ms
  *   - NVIC 优先级分组必须为 NVIC_PriorityGroup_4（全部 4 位都是抢占优先级），
  *     否则 port.c 中的 vPortValidateInterruptPriority() 会触发 configASSERT
  *   - 调用 xQueueSendFromISR 等 "FromISR" API 的中断，其抢占优先级数值必须
  *     >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY（本工程用 5），
  *     本工程 EXTI / USART1 中断优先级统一设为 6
  *   - SVC / PendSV / SysTick 三个异常由 FreeRTOS 接管，通过下面的宏映射，
  *     因此工程中不能再编译包含同名中断函数的 stm32f10x_it.c
  ******************************************************************************
  */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "stm32f10x.h"

/*-------------------- 内核行为 --------------------*/
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configUSE_TICKLESS_IDLE                 0
#define configIDLE_SHOULD_YIELD                 1

/*-------------------- 时钟与节拍 --------------------*/
#define configCPU_CLOCK_HZ                      ( ( unsigned long ) 72000000UL )
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )

/*-------------------- 任务与调度 --------------------*/
#define configMAX_PRIORITIES                    ( 8 )
#define configMINIMAL_STACK_SIZE                ( ( unsigned short ) 128 )
#define configMAX_TASK_NAME_LEN                 ( 16 )
#define configUSE_16_BIT_TICKS                  0
#define configUSE_TASK_NOTIFICATIONS            1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_QUEUE_SETS                    0
#define configUSE_APPLICATION_TASK_TAG          0
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1

/*-------------------- 内存（heap_4） --------------------*/
#define configTOTAL_HEAP_SIZE                   ( ( size_t ) ( 20 * 1024 ) )
#define configAPPLICATION_ALLOCATED_HEAP        0

/*-------------------- 钩子与检查 --------------------*/
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_MALLOC_FAILED_HOOK            1
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

/*-------------------- 软件定时器（未使用） --------------------*/
#define configUSE_TIMERS                        0

/*-------------------- 协程（未使用） --------------------*/
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         ( 2 )

/*-------------------- 可选 API --------------------*/
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskCleanUpResources           0
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetHandle                  1

/*-------------------- 中断优先级 --------------------*/
/* STM32F103 有 4 位优先级，共 16 级（0 最高，15 最低） */
#define configPRIO_BITS                         4

/* 内核自身（PendSV / SysTick）使用的最低优先级 */
#define configLIBRARY_KERNEL_INTERRUPT_PRIORITY         15
#define configKERNEL_INTERRUPT_PRIORITY                 ( configLIBRARY_KERNEL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

/* 允许调用 FromISR API 的最高优先级（数值越小优先级越高） */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5
#define configMAX_SYSCALL_INTERRUPT_PRIORITY            ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

/*-------------------- 调试与断言 --------------------*/
#define configUSE_TRACE_FACILITY                0
#define configGENERATE_RUN_TIME_STATS           0
#define configRECORD_STACK_HIGH_ADDRESS         0

#define configASSERT_DEFINED                    1
#define configASSERT( x )                       if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }

/*-------------------- 中断向量映射（接管 SVC / PendSV / SysTick） --------------------*/
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
