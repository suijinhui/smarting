/**
  ******************************************************************************
  * @file    stm32f10x_it.c
  * @brief   中断服务程序：仅为 DHT11 温湿度例程提供 SysTick 1ms 时基
  *          原七色灯 / 按键 / 串口 echo 版本已备份为
  *          stm32f10x_it.c.bak_20261216_dht11
  ******************************************************************************
  */

#include "stm32f10x_it.h"

/* SysTick 1ms 时基计数，供 main.c 的毫秒延时使用 */
volatile uint32_t g_sys_ms = 0u;

/******************************************************************************/
/*            Cortex-M3 Processor Exceptions Handlers                         */
/******************************************************************************/

void NMI_Handler(void)        { }
void HardFault_Handler(void)  { while (1) { } }
void MemManage_Handler(void)  { while (1) { } }
void BusFault_Handler(void)   { while (1) { } }
void UsageFault_Handler(void) { while (1) { } }
void SVC_Handler(void)        { }
void DebugMon_Handler(void)   { }
void PendSV_Handler(void)     { }

/**
  * @brief  SysTick 1ms 中断：毫秒计数自增
  */
void SysTick_Handler(void)
{
    g_sys_ms++;
}

/*********************** (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
