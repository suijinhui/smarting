<<<<<<< HEAD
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
=======
#include "stm32f10x.h"                                  // 包含 STM32F10x 标准外设库头文件，提供寄存器与库函数定义
// ---------- 硬件映射（野火指南者 STM32F103VET6，依据原理图）----------
// K1(KEY1) 接 PA0，对应 EXTI 线 0，按下时输入高电平，产生上升沿
// K2(KEY2) 接 PC13，对应 EXTI 线 13，按下时输入高电平，产生上升沿
// RGB 灯：红灯接 PB5（低电平点亮），绿灯接 PB0，蓝灯接 PB1
// 蜂鸣器 BEEP 接 PA8，高电平响，低电平不响
// 开发板按键已带硬件消抖，因此中断服务函数里不需要软件延时消抖

#define KEY1_GPIO_PORT   GPIOA                           // K1 所在的 GPIO 端口为 GPIOA
#define KEY1_GPIO_PIN    GPIO_Pin_0                      // K1 对应的引脚为 PA0
#define KEY1_PORT_SOURCE GPIO_PortSourceGPIOA            // K1 的 EXTI 端口来源选择 GPIOA
#define KEY1_PIN_SOURCE  GPIO_PinSource0                 // K1 的 EXTI 引脚来源选择 Pin0
#define KEY1_EXTI_LINE   EXTI_Line0                      // K1 使用外部中断线 0
#define KEY1_IRQn        EXTI0_IRQn                      // K1 对应的中断向量为 EXTI0_IRQn

#define KEY2_GPIO_PORT   GPIOC                           // K2 所在的 GPIO 端口为 GPIOC
#define KEY2_GPIO_PIN    GPIO_Pin_13                     // K2 对应的引脚为 PC13
#define KEY2_PORT_SOURCE GPIO_PortSourceGPIOC            // K2 的 EXTI 端口来源选择 GPIOC
#define KEY2_PIN_SOURCE  GPIO_PinSource13                // K2 的 EXTI 引脚来源选择 Pin13
#define KEY2_EXTI_LINE   EXTI_Line13                     // K2 使用外部中断线 13
#define KEY2_IRQn        EXTI15_10_IRQn                  // PC13 与 EXTI10~15 共用同一个中断向量

#define LED_GPIO_PORT    GPIOB                           // LED 所在的 GPIO 端口为 GPIOB
#define LED_GPIO_PIN     GPIO_Pin_5                      // 本例控制红灯 PB5，改成 Pin_0/Pin_1 可控制绿/蓝灯

#define BEEP_GPIO_PORT   GPIOA                           // 蜂鸣器所在的 GPIO 端口为 GPIOA
#define BEEP_GPIO_PIN    GPIO_Pin_8                      // 蜂鸣器控制引脚为 PA8

static uint8_t led_on = 0;                              // LED 状态标志：0 表示灭，1 表示亮
static uint8_t beep_on = 0;                             // 蜂鸣器状态标志：0 表示不响，1 表示响

static void LED_Set(uint8_t on)                         // 设置 LED 亮灭的函数，参数为 1 亮、0 灭
{
    if (on)                                             // 判断参数，若为非 0 表示要点亮 LED
    {
        GPIO_ResetBits(LED_GPIO_PORT, LED_GPIO_PIN);    // LED 为低电平有效，输出低电平点亮
    }
    else                                                // 否则表示要熄灭 LED
    {
        GPIO_SetBits(LED_GPIO_PORT, LED_GPIO_PIN);      // 输出高电平使 LED 熄灭
    }
}

static void BEEP_Set(uint8_t on)                        // 设置蜂鸣器响停的函数，参数为 1 响、0 停
{
    if (on)                                             // 判断参数，若为非 0 表示要让蜂鸣器响
    {
        GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN);    // 蜂鸣器高电平有效，输出高电平发声
    }
    else                                                // 否则表示要让蜂鸣器停止
    {
        GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN);  // 输出低电平关闭蜂鸣器
    }
}

static void GPIO_Config(void)                           // GPIO 引脚初始化函数
{
    GPIO_InitTypeDef GPIO_InitStructure;                // 定义一个 GPIO 初始化结构体变量

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |       // 使能 GPIOA 时钟，供 K1 和蜂鸣器使用
                           RCC_APB2Periph_GPIOB |       // 使能 GPIOB 时钟，供 LED 使用
                           RCC_APB2Periph_GPIOC, ENABLE);// 使能 GPIOC 时钟，供 K2 使用

    // LED：推挽输出，初始状态为熄灭
    GPIO_InitStructure.GPIO_Pin   = LED_GPIO_PIN;       // 指定要初始化的引脚为 PB5
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;   // 设置 GPIO 模式为通用推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;   // 设置引脚翻转速度为 50MHz
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);      // 调用库函数按以上参数初始化 LED 引脚
    GPIO_SetBits(LED_GPIO_PORT, LED_GPIO_PIN);          // 初始输出高电平，保证 LED 上电不亮

    // 蜂鸣器：推挽输出，初始状态为不响
    GPIO_InitStructure.GPIO_Pin = BEEP_GPIO_PIN;        // 指定要初始化的引脚为 PA8
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);     // 沿用推挽输出、50MHz 参数初始化蜂鸣器引脚
    GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN);      // 初始输出低电平，保证蜂鸣器上电不响

    // 按键：浮空输入，按下产生上升沿触发 EXTI
    GPIO_InitStructure.GPIO_Pin  = KEY1_GPIO_PIN;       // 指定要初始化的引脚为 K1 的 PA0
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;// 设置 GPIO 模式为浮空输入
    GPIO_Init(KEY1_GPIO_PORT, &GPIO_InitStructure);     // 调用库函数初始化 K1 引脚

    GPIO_InitStructure.GPIO_Pin = KEY2_GPIO_PIN;        // 指定要初始化的引脚为 K2 的 PC13
    GPIO_Init(KEY2_GPIO_PORT, &GPIO_InitStructure);     // 沿用浮空输入参数初始化 K2 引脚
}

static void EXTI_Config(void)                           // 外部中断 EXTI 与 NVIC 初始化函数
{
    EXTI_InitTypeDef EXTI_InitStructure;                // 定义一个 EXTI 初始化结构体变量
    NVIC_InitTypeDef NVIC_InitStructure;                // 定义一个 NVIC 初始化结构体变量

    // AFIO 时钟必须开启，才能把 GPIO 引脚映射到 EXTI 中断线
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);// 使能 AFIO 时钟

    GPIO_EXTILineConfig(KEY1_PORT_SOURCE, KEY1_PIN_SOURCE); // 将 PA0 映射到外部中断线 0
    GPIO_EXTILineConfig(KEY2_PORT_SOURCE, KEY2_PIN_SOURCE); // 将 PC13 映射到外部中断线 13

    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;   // 设置 EXTI 工作模式为中断模式
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;   // 设置上升沿触发，因为按键按下为高电平
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;                // 使能所选择的 EXTI 中断线

    EXTI_InitStructure.EXTI_Line = KEY1_EXTI_LINE;      // 选择 K1 对应的外部中断线 0
    EXTI_Init(&EXTI_InitStructure);                     // 按以上参数初始化 EXTI 线 0

    EXTI_InitStructure.EXTI_Line = KEY2_EXTI_LINE;      // 选择 K2 对应的外部中断线 13
    EXTI_Init(&EXTI_InitStructure);                     // 按以上参数初始化 EXTI 线 13

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);     // 设置 NVIC 优先级分组为第 2 组

    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01; // 设置中断通道的抢占优先级为 1
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0x01; // 设置中断通道的子优先级为 1
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;// 使能该中断通道

    NVIC_InitStructure.NVIC_IRQChannel = KEY1_IRQn;     // 选择 K1 的中断通道 EXTI0_IRQn
    NVIC_Init(&NVIC_InitStructure);                     // 按以上参数初始化 K1 的 NVIC

    NVIC_InitStructure.NVIC_IRQChannel = KEY2_IRQn;     // 选择 K2 的中断通道 EXTI15_10_IRQn
    NVIC_Init(&NVIC_InitStructure);                     // 按以上参数初始化 K2 的 NVIC
}

// K1 按下：翻转 LED 状态
void EXTI0_IRQHandler(void)                             // EXTI 线 0 中断服务函数，对应按键 K1
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)      // 检查 EXTI 线 0 是否确实产生了中断请求
    {
        led_on ^= 1;                                    // 将 LED 状态标志取反，实现按一下亮再按一下灭
        LED_Set(led_on);                                // 根据翻转后的标志去点亮或熄灭 LED
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);         // 清除 EXTI 线 0 的中断挂起位，避免重复进入中断
    }
}

// K2 按下：翻转蜂鸣器状态
void EXTI15_10_IRQHandler(void)                         // EXTI 线 10~15 共用的中断服务函数，K2 在线 13
{
    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)      // 检查 EXTI 线 13 是否确实产生了中断请求
    {
        beep_on ^= 1;                                   // 将蜂鸣器状态标志取反，实现按一下响再按一下停
        BEEP_Set(beep_on);                              // 根据翻转后的标志去开启或关闭蜂鸣器
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);         // 清除 EXTI 线 13 的中断挂起位，避免重复进入中断
    }
}

int main(void)                                          // 主函数，程序入口
{
    GPIO_Config();                                      // 第一步：初始化所有用到的 GPIO 引脚
    EXTI_Config();                                      // 第二步：初始化外部中断与 NVIC 中断控制器

    while (1)                                           // 主循环，让程序持续运行不退出
    {
        // 按键的所有处理都已在 EXTI 中断服务函数中完成，主循环无需做任何轮询
>>>>>>> cd863565b4f1685b8cb3ad6007681f5990af92f2
    }
}
