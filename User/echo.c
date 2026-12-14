/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32F103C8T6 —— USART1 ????(Echo)??
  *
  * ????«??_??????_2020-05-06.pdf»?3? USB?????:
  *   CH340G(USB???)  <->  USART1_TX = PA9
  *                            USART1_RX = PA10
  *   ???? 8MHz,PLL ????? 72MHz?
  *
  * ??(????):
  *   - ??/?????? char ??
  *   - ??????:????????
  *   - ??????(?? < 50ms ????):??????????
  *
  * ????:
  *   ??? char ???????????,????????????????;
  *   ??? CHAR_GAP_MS ?????(????????),????????
  *   ????????????????"????",???????????
  *
  * ????:115200-8-N-1,??????
  ******************************************************************************
  */

#include "stm32f10x.h"

/*-------------------- ??????(USART1:PA9-TX / PA10-RX)--------------------*/
#define DEBUG_USARTx            USART1
#define DEBUG_USART_CLK         RCC_APB2Periph_USART1
#define DEBUG_USART_GPIO_CLK    RCC_APB2Periph_GPIOA
#define DEBUG_USART_TX_PORT     GPIOA
#define DEBUG_USART_TX_PIN      GPIO_Pin_9
#define DEBUG_USART_RX_PORT     GPIOA
#define DEBUG_USART_RX_PIN      GPIO_Pin_10
#define DEBUG_USART_BAUDRATE    115200

/* ??????:??????????????????? */
#define CHAR_GAP_MS            50u

/*-------------------- ????(SysTick ??,?????)--------------------*/
static volatile uint32_t s_ms = 0;

static void SysTick_Init(void)
{
    /* SystemCoreClock = 72MHz,SysTick ??? HCLK,?? 72000-1 => 1ms ?? */
    SysTick->LOAD = 72000u - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static uint32_t millis(void)
{
    if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)
    {
        s_ms++;
    }
    return s_ms;
}

/*-------------------- ????? --------------------*/
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(DEBUG_USART_CLK | DEBUG_USART_GPIO_CLK, ENABLE);

    /* TX = PA9:?????? */
    GPIO_InitStructure.GPIO_Pin   = DEBUG_USART_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DEBUG_USART_TX_PORT, &GPIO_InitStructure);

    /* RX = PA10:???? */
    GPIO_InitStructure.GPIO_Pin  = DEBUG_USART_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DEBUG_USART_RX_PORT, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = DEBUG_USART_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(DEBUG_USARTx, &USART_InitStructure);

    USART_Cmd(DEBUG_USARTx, ENABLE);
}

int main(void)
{
    char     last_char = 0;     /* char ???:????????????? */
    uint8_t  has_data  = 0;     /* ?????????? */
    uint32_t last_ch_ms = 0;    /* ???????????(ms) */

    SysTick_Init();
    USART1_Config();

    while (1)
    {
        uint32_t now = millis();

        /* ??????:?? char ??(????),????? */
        if (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_RXNE) == SET)
        {
            last_char  = (char)USART_ReceiveData(DEBUG_USARTx);  /* ????:char */
            last_ch_ms = now;
            has_data   = 1;
        }

        /* ??????:????????,??????????? */
        if ((has_data == 1) && ((uint32_t)(now - last_ch_ms) >= CHAR_GAP_MS))
        {
            char tx_char = last_char;   /* ????:char */

            while (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_TXE) == RESET)
            {
            }
            USART_SendData(DEBUG_USARTx, (uint16_t)tx_char);

            has_data = 0;               /* ?????,??????? */
        }
    }
}
