/**
  ******************************************************************************
  * @file    main.c
  * @brief   ????? STM32F103VET6 —— ?????????? RGB LED
  *
  * ????(??«??_??????_2020-05-06.pdf»??):
  *   KEY1(K1)  -> PA0  -> EXTI Line0    ??????,?????
  *   KEY2(K2)  -> PC13 -> EXTI Line13   ??????,?????
  *   ?? LED_R -> PB5   ?????
  *   ?? LED_G -> PB0   ?????
  *   ?? LED_B -> PB1   ?????
  *
  * ??:
  *   ? KEY1 ????;? KEY2 ????;???????
  *   ??????? EXTI ?????????,????????
  *   ???????? RC ????,?????????????
  ******************************************************************************
  */

#include "stm32f10x.h"

/*-------------------- ?????? --------------------*/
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

/*-------------------- RGB LED ???? --------------------*/
#define LED_GPIO_CLK       RCC_APB2Periph_GPIOB
#define LED_GPIO_PORT      GPIOB
#define LED_R_PIN          GPIO_Pin_5      /* ? */
#define LED_G_PIN          GPIO_Pin_0      /* ? */
#define LED_B_PIN          GPIO_Pin_1      /* ? */

/* LED ??? GPIO,?????,????? */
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

    /* ?????? */
    LED_OFF(LED_R_PIN);
    LED_OFF(LED_G_PIN);
    LED_OFF(LED_B_PIN);
}

static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(KEY1_GPIO_CLK | KEY2_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);

    /* ?????????? RC ??,??????? */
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

    /* ? GPIO ??????? EXTI ? */
    GPIO_EXTILineConfig(KEY1_PORT_SOURCE, KEY1_PIN_SOURCE);
    GPIO_EXTILineConfig(KEY2_PORT_SOURCE, KEY2_PIN_SOURCE);

    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;   /* ?????? */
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

/* KEY1:???? */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        LED_TOGGLE(LED_R_PIN);
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
    }
}

/* KEY2:????(? EXTI10~15 ????,????? Line13) */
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
        /* ???????????? */
    }
}
