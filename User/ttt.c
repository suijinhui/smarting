#include "stm32f10x.h"

/* ---------- Hardware mapping (WildFire ZhinanZhe / STM32F103VET6) ----------
   K1  (KEY1) -> PA0    pressed = high level
   K2  (KEY2) -> PC13   pressed = high level
   LED red    -> PB5    low level lights   (PB0 = green, PB1 = blue)
   BEEP       -> PA8    high level sounds
-------------------------------------------------------------------------- */
#define KEY1_GPIO_PORT   GPIOA
#define KEY1_GPIO_PIN    GPIO_Pin_0
#define KEY2_GPIO_PORT   GPIOC
#define KEY2_GPIO_PIN    GPIO_Pin_13
#define KEY_ON           1
#define KEY_OFF          0

#define LED_GPIO_PORT    GPIOB
#define LED_GPIO_PIN     GPIO_Pin_5      /* red LED; change to Pin_0/Pin_1 for green/blue */
#define LED_CLK          RCC_APB2Periph_GPIOB

#define BEEP_GPIO_PORT   GPIOA
#define BEEP_GPIO_PIN    GPIO_Pin_8
#define BEEP_CLK         RCC_APB2Periph_GPIOA

static void Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        SysTick->LOAD = SystemCoreClock / 1000UL - 1UL;
        SysTick->VAL  = 0UL;
        SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0UL)
        {
        }
        SysTick->CTRL = 0UL;
    }
}

static void GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    /* LED: push-pull output, initially off (high because LED is active-low) */
    GPIO_InitStructure.GPIO_Pin   = LED_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);
    GPIO_SetBits(LED_GPIO_PORT, LED_GPIO_PIN);

    /* Buzzer: push-pull output, initially off (low) */
    GPIO_InitStructure.GPIO_Pin = BEEP_GPIO_PIN;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);
    GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN);

    /* Keys: floating input (the board has hardware debounce) */
    GPIO_InitStructure.GPIO_Pin  = KEY1_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(KEY1_GPIO_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_GPIO_PIN;
    GPIO_Init(KEY2_GPIO_PORT, &GPIO_InitStructure);
}

static uint8_t Key_Scan(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
    if (GPIO_ReadInputDataBit(GPIOx, GPIO_Pin) == KEY_ON)
    {
        Delay_ms(20);                       /* simple debounce */
        while (GPIO_ReadInputDataBit(GPIOx, GPIO_Pin) == KEY_ON)
        {
        }                                   /* wait until released */
        return KEY_ON;
    }
    return KEY_OFF;
}

static void LED_Set(uint8_t on)
{
    if (on)
    {
        GPIO_ResetBits(LED_GPIO_PORT, LED_GPIO_PIN);   /* low level lights */
    }
    else
    {
        GPIO_SetBits(LED_GPIO_PORT, LED_GPIO_PIN);
    }
}

static void BEEP_Set(uint8_t on)
{
    if (on)
    {
        GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN);   /* high level sounds */
    }
    else
    {
        GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN);
    }
}

int main(void)
{
    uint8_t led_on = 0;
    uint8_t beep_on = 0;

    GPIO_Config();

    while (1)
    {
        if (Key_Scan(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == KEY_ON)
        {
            led_on ^= 1;                    /* K1 toggles the LED */
            LED_Set(led_on);
        }

        if (Key_Scan(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == KEY_ON)
        {
            beep_on ^= 1;                   /* K2 toggles the buzzer */
            BEEP_Set(beep_on);
        }
    }
}
