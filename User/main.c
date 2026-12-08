#include "stm32f10x.h"

/* Schematic: BEEP net is connected to PA8 of STM32F103VET6 */
#define BEEP_GPIO_PORT   GPIOA
#define BEEP_GPIO_PIN    GPIO_Pin_8
#define BEEP_GPIO_CLK    RCC_APB2Periph_GPIOA

/* 1 = active-high buzzer, 0 = active-low buzzer.
   If the buzzer does not sound, change this value to 0 and rebuild. */
#define BEEP_ACTIVE_LEVEL   1

#if (BEEP_ACTIVE_LEVEL != 0)
#define BEEP_ON()            GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()           GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#else
#define BEEP_ON()            GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()           GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#endif

/* SOS timing: short = 200 ms, long = 600 ms, gap = 200 ms */
#define BEEP_SHORT_MS        200UL
#define BEEP_LONG_MS         600UL
#define BEEP_GAP_MS          200UL
#define SOS_GROUP_GAP_MS     1000UL

/* 1 = repeat the SOS alarm continuously, 0 = play once and stop */
#define SOS_REPEAT           1

static void BEEP_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;   /* push-pull output */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    BEEP_OFF();                                        /* keep quiet at start */
}

/* Millisecond delay using SysTick polling, no interrupt handler required.
   SystemCoreClock is initialized by SystemInit() in the startup file. */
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

static void Beep(uint32_t on_ms)
{
    BEEP_ON();
    Delay_ms(on_ms);
    BEEP_OFF();
    Delay_ms(BEEP_GAP_MS);
}

int main(void)
{
    uint8_t i;

    BEEP_GPIO_Init();

    while (1)
    {
        /* SOS: ... --- ... */
        for (i = 0; i < 3; i++)
        {
            Beep(BEEP_SHORT_MS);   /* three short beeps */
        }
        for (i = 0; i < 3; i++)
        {
            Beep(BEEP_LONG_MS);    /* three long beeps */
        }
        for (i = 0; i < 3; i++)
        {
            Beep(BEEP_SHORT_MS);   /* three short beeps */
        }

        Delay_ms(SOS_GROUP_GAP_MS);/* pause before the next SOS */

#if (SOS_REPEAT == 0)
        break;                     /* play once only */
#endif
    }

#if (SOS_REPEAT == 0)
    while (1)
    {
    }
#endif
}
