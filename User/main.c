/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32F103 综合例程：SysTick 七色灯 + EXTI 双按键 + USART1 串行 echo
  *
  * 硬件依据《野火_指南者原理图》：
  *   RGB 灯（共阳，低电平点亮）：R=PB5  G=PB0  B=PB1
  *   蜂鸣器 BEEP：PA8（高电平响，低电平不响）
  *   USART1（CH340G）：PA9=TX  PA10=RX，115200-8-N-1，接收走中断
  *   按键 K1：PA0  -> EXTI Line0  -> EXTI0_IRQn     （翻转红灯）
  *   按键 K2：PC13 -> EXTI Line13 -> EXTI15_10_IRQn （翻转蜂鸣器）
  *   SysTick：1ms 时基，七色灯每色精准保持 500ms
  *   外部晶振 8MHz，PLL 到系统时钟 72MHz
  *
  * 功能：
  *   1) 串口收到任意字符立即原样回显（echo），同时识别控制命令：
  *        '0' 红灯常亮 / '1' 全灭 / '2' 七色循环 / '3' 蜂鸣器响 / '4' 蜂鸣器停
  *   2) K1 按键中断翻转红灯，K2 按键中断翻转蜂鸣器（按键介入会退出循环模式）
  *   3) 串口接收使用环形缓冲区：USART1 ISR 写、主循环读；读写边界见 RX_Buf_*
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "stm32f10x_it.h"

/*-------------------- USART1 映射（PA9-TX / PA10-RX）--------------------*/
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

/* 共阳低电平点亮：先全灭(置1)，再把选中位拉低(置0) */
#define LED_ALL_OFF()           GPIO_SetBits(LED_PORT, LED_ALL_PINS)
#define BEEP_ON()               GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()              GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/* 按键映射 */
#define KEY1_GPIO_PORT          GPIOA
#define KEY1_GPIO_PIN           GPIO_Pin_0
#define KEY2_GPIO_PORT          GPIOC
#define KEY2_GPIO_PIN           GPIO_Pin_13

#define COLOR_HOLD_MS           500u            /* 每色保持 500ms */
#define RX_BUF_SIZE             64u             /* 串口接收环形缓冲区容量 */

/* 七色循环标志：1=循环模式（命令 '2' 置位；按键中断介入时清 0，交给按键控制） */
volatile uint8_t g_cycle_mode = 0u;

/*-------------------- 串口接收环形缓冲区（SPSC：ISR 写 / 主循环读）--------------------
 * 读写边界约定（评审重点）：
 *   - s_rx_head 只由 USART1_IRQHandler 修改，s_rx_tail 只由主循环修改；
 *   - head == tail 表示空；(head + 1) % SIZE == tail 表示满（留一个空槽区分满/空）；
  *   - 两个索引均声明为 volatile，保证 ISR 与主循环之间可见；
  *   - uint16_t 索引在 Cortex-M3 上的读/写是原子操作，SPSC 场景无需关中断。
  */
static volatile uint8_t  s_rx_buf[RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0u;   /* 写位置：仅 ISR 修改 */
static volatile uint16_t s_rx_tail = 0u;   /* 读位置：仅主循环修改 */

/* ISR 调用：写入一个字节；缓冲区满则丢弃新字节（不覆盖未读数据） */
void RX_Buf_Write(uint8_t ch)
{
    uint16_t next = (uint16_t)((s_rx_head + 1u) % RX_BUF_SIZE);
    if (next != s_rx_tail)
    {
        s_rx_buf[s_rx_head] = ch;
        s_rx_head = next;
    }
}

/* 主循环调用：读一个字节；缓冲区空返回 0 */
static uint8_t RX_Buf_Read(uint8_t *pch)
{
    if (s_rx_tail == s_rx_head)
    {
        return 0u;
    }
    *pch = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % RX_BUF_SIZE);
    return 1u;
}

/* 七色表：红 绿 蓝 黄(R+G) 青(G+B) 品红(R+B) 白(R+G+B) */
static const uint16_t s_color_table[7] =
{
    GPIO_Pin_5,
    GPIO_Pin_0,
    GPIO_Pin_1,
    GPIO_Pin_5 | GPIO_Pin_0,
    GPIO_Pin_0 | GPIO_Pin_1,
    GPIO_Pin_5 | GPIO_Pin_1,
    GPIO_Pin_5 | GPIO_Pin_0 | GPIO_Pin_1
};

/* 按颜色掩码点亮：先全灭，再拉低选中位 */
static void LED_SetColor(uint16_t mask)
{
    GPIO_SetBits(GPIOB, LED_ALL_PINS);
    GPIO_ResetBits(GPIOB, mask);
}

/* 阻塞发送一个字符（等待 TXE 置位） */
static void USART1_PutChar(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
}

static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Pin   = GPIO_Pin_5 | GPIO_Pin_0 | GPIO_Pin_1;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &g);
    GPIO_SetBits(GPIOB, LED_ALL_PINS);          /* 上电全灭 */
}

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    g.GPIO_Pin   = GPIO_Pin_8;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);          /* 上电不响 */
}

static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    g.GPIO_Speed = GPIO_Speed_50MHz;

    g.GPIO_Pin = GPIO_Pin_0;                    /* K1 = PA0 */
    GPIO_Init(GPIOA, &g);
    g.GPIO_Pin = GPIO_Pin_13;                   /* K2 = PC13 */
    GPIO_Init(GPIOC, &g);
}

static void USART1_Config(void)
{
    GPIO_InitTypeDef g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef n;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    /* TX = PA9：复用推挽 */
    g.GPIO_Pin   = GPIO_Pin_9;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);

    /* RX = PA10：浮空输入 */
    g.GPIO_Pin  = GPIO_Pin_10;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &g);

    u.USART_BaudRate            = 115200;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &u);

    /* USART1 接收中断：抢占优先级 1、子优先级 0 */
    n.NVIC_IRQChannel                   = USART1_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 0x01;
    n.NVIC_IRQChannelSubPriority        = 0x00;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

static void EXTI_Config(void)
{
    EXTI_InitTypeDef e;
    NVIC_InitTypeDef n;

    /* AFIO 时钟必须开启，才能把 GPIO 映射到 EXTI 线 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);    /* K1 -> Line0  */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);   /* K2 -> Line13 */

    e.EXTI_Mode    = EXTI_Mode_Interrupt;
    e.EXTI_Trigger = EXTI_Trigger_Rising;                          /* 按下为高电平，上升沿 */
    e.EXTI_LineCmd = ENABLE;

    e.EXTI_Line = EXTI_Line0;
    EXTI_Init(&e);
    e.EXTI_Line = EXTI_Line13;
    EXTI_Init(&e);

    /* K1：抢占优先级 1、子优先级 1 */
    n.NVIC_IRQChannel                   = EXTI0_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 0x01;
    n.NVIC_IRQChannelSubPriority        = 0x01;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);

    /* K2：抢占优先级 1、子优先级 2（PC13 与 EXTI10~15 共用向量） */
    n.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    n.NVIC_IRQChannelSubPriority        = 0x02;
    NVIC_Init(&n);
}

int main(void)
{
    uint8_t  ch;
    uint8_t  color_idx = 0u;
    uint32_t last_ms   = 0u;

    /* 中断分组：2 位抢占优先级 + 2 位子优先级（USART1 / EXTI 均在此组下配置） */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    LED_GPIO_Config();
    BEEP_GPIO_Config();
    KEY_GPIO_Config();
    USART1_Config();
    EXTI_Config();

    /* SysTick 1ms 时基：SystemCoreClock=72MHz -> 72000-1 */
    SysTick_Config(SystemCoreClock / 1000);

    while (1)
    {
        /* 串口接收：ISR 已把字符放入环形缓冲区，主循环取出 -> echo + 命令解析 */
        if (RX_Buf_Read(&ch) != 0u)
        {
            USART1_PutChar((char)ch);           /* echo：原样回显收到的字符 */

            switch (ch)
            {
                case '0':                       /* 红灯常亮 */
                    g_cycle_mode = 0u;
                    LED_SetColor(GPIO_Pin_5);
                    break;
                case '1':                       /* 全部熄灭 */
                    g_cycle_mode = 0u;
                    LED_ALL_OFF();
                    break;
                case '2':                       /* 启动七色循环 */
                    g_cycle_mode = 1u;
                    color_idx    = 0u;
                    last_ms      = g_sys_ms;
                    LED_SetColor(s_color_table[color_idx]);
                    break;
                case '3':                       /* 蜂鸣器响 */
                    BEEP_ON();
                    break;
                case '4':                       /* 蜂鸣器停 */
                    BEEP_OFF();
                    break;
                default:
                    break;
            }
        }

        /* 七色循环：每 500ms 精准切一色；累加基准避免累计漂移 */
        if ((g_cycle_mode != 0u) &&
            ((uint32_t)(g_sys_ms - last_ms) >= COLOR_HOLD_MS))
        {
            last_ms   += COLOR_HOLD_MS;
            color_idx  = (uint8_t)((color_idx + 1u) % 7u);
            LED_SetColor(s_color_table[color_idx]);
        }
    }
}
