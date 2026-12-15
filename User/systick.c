/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32F103C8T6 —— SysTick ????? + ????????/???
  *
  * ????«??_??????_2020-05-06.pdf»:
  *   RGB ???(??,?????):LED_R = PB5,LED_G = PB0,LED_B = PB1
  *   ??? BEEP = PA8(PA8 ? S8050->S8550 ????,??????????)
  *   USB ??? CH340G -> USART1:PA9 = TX,PA10 = RX,115200-8-N-1
  *   ???? 8MHz,PLL ????? 72MHz
  *
  * ??:
  *   1) SysTick ?? 1ms ??,??????????? 500ms ?????
  *   2) ???? char ?????(???):
  *        '0' -> ?????(????)
  *        '1' -> ?????
  *        '2' -> ???????(???? 500ms)
  *        '3' -> ????
  *        '4' -> ?????
  *   ??:??"??0/??1"???"?????",??????????
  *         0=??1=?;????,??? switch ??? case ???
  ******************************************************************************
  */

#include "stm32f10x.h"

/*-------------------- ??????(USART1:PA9-TX / PA10-RX)--------------------*/
#define DEBUG_USARTx            USART1
#define DEBUG_USART_CLK         RCC_APB2Periph_USART1
#define DEBUG_USART_GPIO_CLK    RCC_APB2Periph_GPIOA
#define DEBUG_USART_TX_PIN      GPIO_Pin_9
#define DEBUG_USART_RX_PIN      GPIO_Pin_10
#define DEBUG_USART_BAUDRATE    115200

/*-------------------- RGB ??????? --------------------*/
#define LED_PORT                GPIOB
#define LED_R_PIN               GPIO_Pin_5      /* ? */
#define LED_G_PIN               GPIO_Pin_0      /* ? */
#define LED_B_PIN               GPIO_Pin_1      /* ? */
#define LED_ALL_PINS            (LED_R_PIN | LED_G_PIN | LED_B_PIN)

#define BEEP_PORT               GPIOA
#define BEEP_PIN                GPIO_Pin_8

/* ?????:???(?1),????????(?0) */
#define LED_ALL_OFF()           GPIO_SetBits(LED_PORT, LED_ALL_PINS)
#define BEEP_ON()               GPIO_SetBits(BEEP_PORT, BEEP_PIN)    /* PA8 ? -> ? */
#define BEEP_OFF()              GPIO_ResetBits(BEEP_PORT, BEEP_PIN)  /* PA8 ? -> ?? */

#define COLOR_HOLD_MS           500u            /* ?????? 500ms */

/* SysTick ????,? stm32f10x_it.c ? SysTick_Handler ??? */
extern volatile uint32_t g_sys_ms;

/* ??:???????(R+G)??(G+B)???(R+B)??(R+G+B) */
static const uint16_t s_color_table[7] =
{
    LED_R_PIN,                          /* ? */
    LED_G_PIN,                          /* ? */
    LED_B_PIN,                          /* ? */
    LED_R_PIN | LED_G_PIN,              /* ? */
    LED_G_PIN | LED_B_PIN,              /* ? */
    LED_R_PIN | LED_B_PIN,              /* ?? */
    LED_R_PIN | LED_G_PIN | LED_B_PIN   /* ? */
};

typedef enum
{
    LED_MODE_OFF = 0,   /* ?? */
    LED_MODE_SINGLE,    /* ???? */
    LED_MODE_CYCLE      /* ???? */
} LedMode;

static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LED_ALL_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_PORT, &GPIO_InitStructure);

    LED_ALL_OFF();   /* ???? */
}

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();      /* ???? */
}

static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(DEBUG_USART_CLK | DEBUG_USART_GPIO_CLK, ENABLE);

    /* TX = PA9:?????? */
    GPIO_InitStructure.GPIO_Pin   = DEBUG_USART_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* RX = PA10:???? */
    GPIO_InitStructure.GPIO_Pin  = DEBUG_USART_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = DEBUG_USART_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(DEBUG_USARTx, &USART_InitStructure);

    USART_Cmd(DEBUG_USARTx, ENABLE);
}

/* ???????:???,??????? */
static void LED_SetColor(uint16_t color_mask)
{
    LED_ALL_OFF();
    GPIO_ResetBits(LED_PORT, color_mask);
}

int main(void)
{
    LedMode  led_mode   = LED_MODE_OFF;
    uint8_t  color_idx  = 0;
    uint32_t last_ms    = 0;

    LED_GPIO_Config();
    BEEP_GPIO_Config();
    USART1_Config();

    /* SysTick 1ms ??:SystemCoreClock=72MHz -> 72000-1,?????? */
    SysTick_Config(SystemCoreClock / 1000);

    while (1)
    {
        /* ?????? char ??? */
        if (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_RXNE) == SET)
        {
            char cmd = (char)USART_ReceiveData(DEBUG_USARTx);   /* ????:char */

            switch (cmd)
            {
                case '0':   /* ?????(????) */
                    led_mode = LED_MODE_SINGLE;
                    LED_SetColor(LED_R_PIN);
                    break;

                case '1':   /* ????? */
                    led_mode = LED_MODE_OFF;
                    LED_ALL_OFF();
                    break;

                case '2':   /* ??????? */
                    led_mode  = LED_MODE_CYCLE;
                    color_idx = 0;
                    last_ms   = g_sys_ms;
                    LED_SetColor(s_color_table[color_idx]);
                    break;

                case '3':   /* ???? */
                    BEEP_ON();
                    break;

                case '4':   /* ????? */
                    BEEP_OFF();
                    break;

                default:
                    break;
            }
        }

        /* ????:? 500ms ?????? */
        if ((led_mode == LED_MODE_CYCLE) && ((uint32_t)(g_sys_ms - last_ms) >= COLOR_HOLD_MS))
        {
            last_ms += COLOR_HOLD_MS;                 /* ????,?????? */
            color_idx = (color_idx + 1) % 7;
            LED_SetColor(s_color_table[color_idx]);
        }
    }
}
