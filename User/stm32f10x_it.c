/**
  ******************************************************************************
  * @file    stm32f10x_it.c
  * @brief   中断服务程序：SysTick 1ms 时基 / USART1 接收 / EXTI 双按键
  *          与 main.c 配套，实现七色灯 + 双按键 + 串行 echo 三合一例程。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f10x_it.h"

/* SysTick 1ms 时基计数，供主程序做精准 500ms 定时 */
volatile uint32_t g_sys_ms = 0;

/* 供 main.c 访问的按键状态（由中断翻转，主循环读取） */
volatile uint8_t g_key1_led_state = 0;   /* 红灯按键状态：0 灭 / 1 亮 */
volatile uint8_t g_key2_beep_state = 0;  /* 蜂鸣器按键状态：0 停 / 1 响 */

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

/******************************************************************************/
/*                 STM32F10x Peripherals Interrupt Handlers                   */
/******************************************************************************/

/**
  * @brief  USART1 接收中断：把收到的字节写入环形缓冲区，由主循环回显与解析。
  *         清标志顺序：先读 SR 再读 DR（库函数 USART_ReceiveData 内完成），
  *         这样可清除 RXNE 及可能同时置位的 ORE 溢出错误标志，避免卡在中断里。
  */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)USART_ReceiveData(USART1);
        RX_Buf_Write(ch);
    }
}

/**
  * @brief  EXTI Line0 中断：K1(PA0) 按下，翻转红灯状态。
  *         开发板按键带硬件消抖，无需软件延时。中断返回前必须清挂起位。
  */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        g_key1_led_state ^= 1u;     /* 翻转：按一下亮、再按一下灭 */

        if (g_key1_led_state != 0u)
        {
            GPIO_ResetBits(GPIOB, GPIO_Pin_5);   /* 共阳低电平点亮 */
        }
        else
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_5);     /* 熄灭 */
        }

        EXTI_ClearITPendingBit(EXTI_Line0);      /* 清挂起位，避免重复进入中断 */
    }
}

/**
  * @brief  EXTI Line10~15 共用中断：K2(PC13) 在 Line13，按下翻转蜂鸣器。
  *         先判断 Line13 是否真的产生中断，再处理并只清 Line13 的挂起位。
  */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line13) != RESET)
    {
        g_key2_beep_state ^= 1u;     /* 翻转：按一下响、再按一下停 */

        if (g_key2_beep_state != 0u)
        {
            GPIO_SetBits(GPIOA, GPIO_Pin_8);     /* PA8 高电平 -> 响 */
        }
        else
        {
            GPIO_ResetBits(GPIOA, GPIO_Pin_8);   /* 低电平 -> 停 */
        }

        EXTI_ClearITPendingBit(EXTI_Line13);     /* 只清本线的挂起位 */
    }
}

/*********************** (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
