/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火指南者 STM32F103VET6 —— 外部中断按键开关控制 RGB LED
  *
  * 硬件连接（依据《野火_指南者原理图_2020-05-06.pdf》核对）：
  *   KEY1(K1)  -> PA0  -> EXTI Line0    按下为高电平，上升沿触发
  *   KEY2(K2)  -> PC13 -> EXTI Line13   按下为高电平，上升沿触发
  *   红灯 LED_R -> PB5   低电平点亮
  *   绿灯 LED_G -> PB0   低电平点亮
  *   蓝灯 LED_B -> PB1   低电平点亮
  *
  * 功能：
  *   按 KEY1 翻转红灯；按 KEY2 翻转绿灯；蓝灯保持熄灭。
  *   按键处理全部在 EXTI 中断服务函数中完成，主循环不做轮询。
  *   指南者按键电路带 RC 硬件消抖，因此中断里不再做软件延时。
  ******************************************************************************
  */

#include "stm32f10x.h"

/*-------------------- 按键硬件映射 --------------------*/
#define KEY1_GPIO_CLK      RCC_APB2Periph_GPIOA
#define KEY1_GPIO_PORT     GPIOA
#define KEY1_GPIO_PIN      GPIO_Pin_0
#define KEY1_PORT_SOURCE   GPIO_PortSourceGPIOA
#define KEY1_PIN_SOURCE    GPIO_PinSource0
#define KEY1_EXTI_LINE     EXTI_Line0
#define KEY1_IRQn          EXTI0_IRQn

#define KEY2_GPIO_CLK      RCC_APB2Periph_GPIOC
#define KEY2_GPIO_PORT     GPIOC
#define KEY2_GPIO_PIN      GPIO_Pin_13
#define KEY2_PORT_SOURCE   GPIO_PortSourceGPIOC
#define KEY2_PIN_SOURCE    GPIO_PinSource13
#define KEY2_EXTI_LINE     EXTI_Line13
#define KEY2_IRQn          EXTI15_10_IRQn

/*-------------------- RGB LED 硬件映射 --------------------*/
#define LED_GPIO_CLK       RCC_APB2Periph_GPIOB
#define LED_GPIO_PORT      GPIOB
#define LED_R_PIN          GPIO_Pin_5      /* 红 */
#define LED_G_PIN          GPIO_Pin_0      /* 绿 */
#define LED_B_PIN          GPIO_Pin_1      /* 蓝 */

/* LED 阴极接 GPIO，低电平点亮，高电平熄灭 */
#define LED_ON(pin)        GPIO_ResetBits(LED_GPIO_PORT, (pin))
#define LED_OFF(pin)       GPIO_SetBits(LED_GPIO_PORT, (pin))
#define LED_TOGGLE(pin)    ((LED_GPIO_PORT->ODR & (pin)) ? LED_ON(pin) : LED_OFF(pin))

static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);

    /* 上电全部熄灭 */
    LED_OFF(LED_R_PIN);
    LED_OFF(LED_G_PIN);
    LED_OFF(LED_B_PIN);
}

static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(KEY1_GPIO_CLK | KEY2_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);

    /* 按键外部电路带下拉和 RC 消抖，配置为浮空输入 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = KEY1_GPIO_PIN;
    GPIO_Init(KEY1_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_GPIO_PIN;
    GPIO_Init(KEY2_GPIO_PORT, &GPIO_InitStructure);
}

static void EXTI_Config(void)
{
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 将 GPIO 引脚映射到对应 EXTI 线 */
    GPIO_EXTILineConfig(KEY1_PORT_SOURCE, KEY1_PIN_SOURCE);
    GPIO_EXTILineConfig(KEY2_PORT_SOURCE, KEY2_PIN_SOURCE);

    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;   /* 按下为高电平 */
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;

    EXTI_InitStructure.EXTI_Line = KEY1_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = KEY2_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;

    NVIC_InitStructure.NVIC_IRQChannel = KEY1_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = KEY2_IRQn;
    NVIC_Init(&NVIC_InitStructure);
}

/* KEY1：翻转红灯 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        LED_TOGGLE(LED_R_PIN);
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
    }
}

/* KEY2：翻转绿灯（与 EXTI10~15 共用向量，这里只处理 Line13） */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        LED_TOGGLE(LED_G_PIN);
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
    }
}

int main(void)
{
    LED_GPIO_Config();
    KEY_GPIO_Config();
    EXTI_Config();

    while (1)
    {
        /* 所有按键动作均由中断完成 */
    }
}
