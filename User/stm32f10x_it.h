/**
  ******************************************************************************
  * @file    stm32f10x_it.h
  * @brief   中断服务函数声明与全局状态声明
  ******************************************************************************
  */

#ifndef __STM32F10x_IT_H
#define __STM32F10x_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f10x.h"

/* Exported functions -------------------------------------------------------- */

/* 系统异常 */
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void SVC_Handler(void);
void DebugMon_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);

/* 外设中断 */
void USART1_IRQHandler(void);
void EXTI0_IRQHandler(void);
void EXTI15_10_IRQHandler(void);

/* 串口环形缓冲区写入接口（由 main.c 实现，USART1 中断调用） */
void RX_Buf_Write(uint8_t ch);

/* 全局状态（在 stm32f10x_it.c 中定义） */
extern volatile uint32_t g_sys_ms;
extern volatile uint8_t  g_key1_led_state;
extern volatile uint8_t  g_key2_beep_state;

#ifdef __cplusplus
}
#endif

#endif /* __STM32F10x_IT_H */
