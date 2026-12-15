/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32F103C8T6 —— SysTick 精准七色灯 + 串口上位机控制灯/蜂鸣器
  *
  * 硬件依据《野火_指南者原理图_2020-05-06.pdf》：
  *   RGB 七色灯（共阳，低电平点亮）：LED_R = PB5，LED_G = PB0，LED_B = PB1
  *   蜂鸣器 BEEP = PA8（PA8 经 S8050->S8550 两级驱动，高电平响、低电平不响）
  *   USB 转串口 CH340G -> USART1：PA9 = TX，PA10 = RX，115200-8-N-1
  *   外部晶振 8MHz，PLL 到系统时钟 72MHz
  *
  * 功能：
  *   1) SysTick 产生 1ms 时基，七色灯每个颜色精准保持 500ms 循环切换。
  *   2) 串口输入 char 型命令控制（上位机）：
  *        '0' -> 点亮单色灯（红色常亮）
  *        '1' -> 熄灭所有灯
  *        '2' -> 启动七色灯循环（每色精准 500ms）
  *        '3' -> 蜂鸣器响
  *        '4' -> 蜂鸣器不响
  *   说明：原文"输入0/输入1"均写作"控制灯的亮"，此处按开关语义实现为
  *         0=亮、1=灭；若需调整，改下面 switch 中对应 case 即可。
  ******************************************************************************
  */

#include "stm32f10x.h"

/*-------------------- 串口硬件映射（USART1：PA9-TX / PA10-RX）--------------------*/
#define DEBUG_USARTx            USART1
#define DEBUG_USART_CLK         RCC_APB2Periph_USART1
#define DEBUG_USART_GPIO_CLK    RCC_APB2Periph_GPIOA
#define DEBUG_USART_TX_PIN      GPIO_Pin_9
#define DEBUG_USART_RX_PIN      GPIO_Pin_10
#define DEBUG_USART_BAUDRATE    115200

/*-------------------- RGB 灯与蜂鸣器映射 --------------------*/
#define LED_PORT                GPIOB
#define LED_R_PIN               GPIO_Pin_5      /* 红 */
#define LED_G_PIN               GPIO_Pin_0      /* 绿 */
#define LED_B_PIN               GPIO_Pin_1      /* 蓝 */
#define LED_ALL_PINS            (LED_R_PIN | LED_G_PIN | LED_B_PIN)

#define BEEP_PORT               GPIOA
#define BEEP_PIN                GPIO_Pin_8

/* 低电平点亮：先全灭(置1)，再把选中颜色拉低(置0) */
#define LED_ALL_OFF()           GPIO_SetBits(LED_PORT, LED_ALL_PINS)
#define BEEP_ON()               GPIO_SetBits(BEEP_PORT, BEEP_PIN)    /* PA8 高 -> 响 */
#define BEEP_OFF()              GPIO_ResetBits(BEEP_PORT, BEEP_PIN)  /* PA8 低 -> 不响 */

#define COLOR_HOLD_MS           500u            /* 每个颜色保持 500ms */

/* SysTick 毫秒计数，在 stm32f10x_it.c 的 SysTick_Handler 中自增 */
extern volatile uint32_t g_sys_ms;

/* 七色：红、绿、蓝、黄(R+G)、青(G+B)、品红(R+B)、白(R+G+B) */
static const uint16_t s_color_table[7] =
{
    LED_R_PIN,                          /* 红 */
    LED_G_PIN,                          /* 绿 */
    LED_B_PIN,                          /* 蓝 */
    LED_R_PIN | LED_G_PIN,              /* 黄 */
    LED_G_PIN | LED_B_PIN,              /* 青 */
    LED_R_PIN | LED_B_PIN,              /* 品红 */
    LED_R_PIN | LED_G_PIN | LED_B_PIN   /* 白 */
};

typedef enum
{
    LED_MODE_OFF = 0,   /* 灭灯 */
    LED_MODE_SINGLE,    /* 单色常亮 */
    LED_MODE_CYCLE      /* 七色循环 */
} LedMode;

static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LED_ALL_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_PORT, &GPIO_InitStructure);

    LED_ALL_OFF();   /* 上电全灭 */
}

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();      /* 上电不响 */
}

static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(DEBUG_USART_CLK | DEBUG_USART_GPIO_CLK, ENABLE);

    /* TX = PA9：复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = DEBUG_USART_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* RX = PA10：浮空输入 */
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

/* 按颜色掩码点亮：先全灭，再拉低选中的位 */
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

    /* SysTick 1ms 中断：SystemCoreClock=72MHz -> 72000-1，精准毫秒时基 */
    SysTick_Config(SystemCoreClock / 1000);

    while (1)
    {
        /* 串口收到一个 char 型命令 */
        if (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_RXNE) == SET)
        {
            char cmd = (char)USART_ReceiveData(DEBUG_USARTx);   /* 输入类型：char */

            switch (cmd)
            {
                case '0':   /* 点亮单色灯（红色常亮） */
                    led_mode = LED_MODE_SINGLE;
                    LED_SetColor(LED_R_PIN);
                    break;

                case '1':   /* 熄灭所有灯 */
                    led_mode = LED_MODE_OFF;
                    LED_ALL_OFF();
                    break;

                case '2':   /* 启动七色灯循环 */
                    led_mode  = LED_MODE_CYCLE;
                    color_idx = 0;
                    last_ms   = g_sys_ms;
                    LED_SetColor(s_color_table[color_idx]);
                    break;

                case '3':   /* 蜂鸣器响 */
                    BEEP_ON();
                    break;

                case '4':   /* 蜂鸣器不响 */
                    BEEP_OFF();
                    break;

                default:
                    break;
            }
        }

        /* 七色循环：每 500ms 精准切换一色 */
        if ((led_mode == LED_MODE_CYCLE) && ((uint32_t)(g_sys_ms - last_ms) >= COLOR_HOLD_MS))
        {
            last_ms += COLOR_HOLD_MS;                 /* 累加基准，避免累计漂移 */
            color_idx = (color_idx + 1) % 7;
            LED_SetColor(s_color_table[color_idx]);
        }
    }
}
