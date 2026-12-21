/**
  ******************************************************************************
  * @file    freertos_five_funcs.c
  * @brief   FreeRTOS v9.0.0 版「五大功能」单文件工程（STM32F103ZE / 野火指南者）
  *
  * 硬件依据《野火_指南者原理图_2020-05-06.pdf》：
  *   RGB 七色灯（共阳，低电平点亮）：LED_R = PB5，LED_G = PB0，LED_B = PB1
  *   蜂鸣器 BEEP = PA8（高电平响、低电平不响）
  *   按键 K1(KEY1) = PA0  -> EXTI Line0 ，按下为高电平（上升沿）
  *   按键 K2(KEY2) = PC13 -> EXTI Line13，按下为高电平（上升沿）
  *   USB 转串口 CH340G -> USART1：PA9 = TX，PA10 = RX，115200-8-N-1
  *   DHT11 数据线 = PE6（单总线，开漏 + 上拉）
  *   外部晶振 8MHz，PLL 到系统时钟 72MHz
  *
  * 五个功能与对应的 FreeRTOS 任务：
  *   功能1 七色闪烁状态  -> Task_LED     ：七色循环（红绿蓝黄青品红白），每色 500ms
  *   功能2 蜂鸣器 SOS    -> Task_BEEP    ：摩尔斯 ··· −−− ··· 循环播放
  *   功能3 K1/K2 按键    -> Task_KEY     ：EXTI 中断投递事件 + 任务内 20ms 消抖
  *   功能4 串口回显(char) -> Task_UART    ：USART1 收到一个 char 原样回发，并解析命令
  *   功能5 采样+串口上报 -> Task_SENSOR  ：DHT11 每 2s 采样一次并通过串口上报
 *   新增   STemWin 屏幕   -> Task_GUI     ：ILI9341(FSMC) 点亮并显示温湿度 / 个人信息
 *
 * 屏幕功能（K1 切换）：
 *   模式 0 ENV MONITOR ：实时温度 / 湿度（来自 Task_SENSOR 的最新读数）
 *   模式 1 MY PROFILE  ：姓名 隋锦辉、班级 24应物2班、学号 249051191054
 *   注意：K1 现在专用于切换屏幕模式；RGB 灯模式仍可用串口命令 '0'/'1'/'2' 切换
  *
  * 任务间通信：
  *   qKey       (队列)  EXTI 中断 -> Task_KEY     ，投递按键编号
  *   qUartRx    (队列)  USART1 中断 -> Task_UART  ，投递收到的 char
  *   qLedCmd    (队列)  Task_KEY / Task_UART -> Task_LED    ，投递灯模式
  *   qBeepCmd   (队列)  Task_KEY / Task_UART -> Task_BEEP   ，投递蜂鸣器命令
  *   qSensorCmd (队列)  Task_UART -> Task_SENSOR ，请求立即采样
  *   mUart      (互斥量) 保护 USART1 发送，多个任务同时打印不会互相插字符
  *
  * 串口命令（发送单个字符，字符本身会被原样回显）：
  *   '0' -> RGB 单色常亮（红）
  *   '1' -> RGB 全灭
  *   '2' -> RGB 七色循环（每色 500ms）
  *   '3' -> 蜂鸣器开始 SOS
  *   '4' -> 蜂鸣器停止
  *   '5' -> 立即采样一次 DHT11
  *   'h' -> 打印命令帮助
  *
  * 串口波特率：115200-8-N-1，无流控。
  *
  * 注意：SVC / PendSV / SysTick 已被 FreeRTOS 接管（见 FreeRTOSConfig.h），
  *       因此本工程不再编译 stm32f10x_it.c，所有中断服务函数都在本文件内。
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* STemWin（V5.32，Keil CM3 OS 版） */
#include "GUI.h"
#include "GUIDRV_FlexColor.h"

/*============================================================================*/
/*                              硬件引脚映射                                  */
/*============================================================================*/

/*-------------------- RGB 七色灯（共阳，低电平点亮）--------------------*/
#define LED_GPIO_CLK            RCC_APB2Periph_GPIOB
#define LED_PORT                GPIOB
#define LED_R_PIN               GPIO_Pin_5      /* 红 */
#define LED_G_PIN               GPIO_Pin_0      /* 绿 */
#define LED_B_PIN               GPIO_Pin_1      /* 蓝 */
#define LED_ALL_PINS            (LED_R_PIN | LED_G_PIN | LED_B_PIN)

/*-------------------- 蜂鸣器（高电平响）--------------------*/
#define BEEP_GPIO_CLK           RCC_APB2Periph_GPIOA
#define BEEP_PORT               GPIOA
#define BEEP_PIN                GPIO_Pin_8

/*-------------------- K1 / K2 按键（按下为高电平，上升沿触发）--------------------*/
#define KEY1_GPIO_CLK           RCC_APB2Periph_GPIOA
#define KEY1_PORT               GPIOA
#define KEY1_PIN                GPIO_Pin_0
#define KEY1_PORT_SOURCE        GPIO_PortSourceGPIOA
#define KEY1_PIN_SOURCE         GPIO_PinSource0
#define KEY1_EXTI_LINE          EXTI_Line0
#define KEY1_IRQn               EXTI0_IRQn

#define KEY2_GPIO_CLK           RCC_APB2Periph_GPIOC
#define KEY2_PORT               GPIOC
#define KEY2_PIN                GPIO_Pin_13
#define KEY2_PORT_SOURCE        GPIO_PortSourceGPIOC
#define KEY2_PIN_SOURCE         GPIO_PinSource13
#define KEY2_EXTI_LINE          EXTI_Line13
#define KEY2_IRQn               EXTI15_10_IRQn

/*-------------------- USART1（PA9-TX / PA10-RX）--------------------*/
#define DEBUG_USARTx            USART1
#define DEBUG_USART_CLK         RCC_APB2Periph_USART1
#define DEBUG_USART_GPIO_CLK    RCC_APB2Periph_GPIOA
#define DEBUG_USART_TX_PIN      GPIO_Pin_9
#define DEBUG_USART_RX_PIN      GPIO_Pin_10
#define DEBUG_USART_BAUDRATE    115200
#define DEBUG_USART_IRQn        USART1_IRQn

/*-------------------- DHT11（单总线）--------------------*/
#define DHT11_GPIO_CLK          RCC_APB2Periph_GPIOE
#define DHT11_GPIO_PORT         GPIOE
#define DHT11_GPIO_PIN          GPIO_Pin_6

/*-------------------- ILI9341 液晶（FSMC NE1 + A16）--------------------*/
/* 依据《野火_指南者原理图》：FSMC_D0~D15 / NE1=PD7 / A16=PD11 /
 * NOE=PD4 / NWE=PD5 / LCD_RST=PE1 / LCD_BL=PD12（低电平点亮） */
#define ILI9341_RST_PORT        GPIOE
#define ILI9341_RST_PIN         GPIO_Pin_1
#define ILI9341_BL_PORT         GPIOD
#define ILI9341_BL_PIN          GPIO_Pin_12

/* Bank1_NORSRAM1，A16 接 D/CX；16 位总线时 HADDR[17]=FSMC_A16 */
#define ILI9341_CMD_ADDR        ((uint32_t)0x60000000u)   /* A16 = 0 -> 命令 */
#define ILI9341_DATA_ADDR       ((uint32_t)0x60020000u)   /* A16 = 1 -> 数据 */
#define ILI9341_CMD             (*(volatile uint16_t *)ILI9341_CMD_ADDR)
#define ILI9341_RAM             (*(volatile uint16_t *)ILI9341_DATA_ADDR)

#define ILI9341_XSIZE           240u    /* 竖屏 */
#define ILI9341_YSIZE           320u

/*-------------------- XPT2046 电阻触摸屏（模拟 SPI）--------------------*/
/* 野火指南者：DCLK=PE0 / CS=PD13 / DIN(MOSI)=PE2 / DOUT(MISO)=PE3 / PENIRQ=PE4 */
#define TP_CLK_PORT             GPIOE
#define TP_CLK_PIN              GPIO_Pin_0
#define TP_MOSI_PORT            GPIOE
#define TP_MOSI_PIN             GPIO_Pin_2
#define TP_MISO_PORT            GPIOE
#define TP_MISO_PIN             GPIO_Pin_3
#define TP_CS_PORT              GPIOD
#define TP_CS_PIN               GPIO_Pin_13
#define TP_IRQ_PORT             GPIOE
#define TP_IRQ_PIN              GPIO_Pin_4

#define TP_CLK_HIGH()           GPIO_SetBits(TP_CLK_PORT, TP_CLK_PIN)
#define TP_CLK_LOW()            GPIO_ResetBits(TP_CLK_PORT, TP_CLK_PIN)
#define TP_MOSI_HIGH()          GPIO_SetBits(TP_MOSI_PORT, TP_MOSI_PIN)
#define TP_MOSI_LOW()           GPIO_ResetBits(TP_MOSI_PORT, TP_MOSI_PIN)
#define TP_MISO_READ()          GPIO_ReadInputDataBit(TP_MISO_PORT, TP_MISO_PIN)
#define TP_CS_SELECT()          GPIO_ResetBits(TP_CS_PORT, TP_CS_PIN)   /* CS 低有效 */
#define TP_CS_DESELECT()        GPIO_SetBits(TP_CS_PORT, TP_CS_PIN)
#define TP_PEN_PRESSED()        (GPIO_ReadInputDataBit(TP_IRQ_PORT, TP_IRQ_PIN) == Bit_RESET)

#define TP_CH_X                 0x90u   /* 读 X 坐标：驱动 Y+ */
#define TP_CH_Y                 0xD0u   /* 读 Y 坐标：驱动 X+ */

/* 默认校准：ADC 原始值范围 -> 屏幕像素（野火指南者电阻屏经验值，点击切屏足够） */
#define TP_ADC_X_MIN            190u
#define TP_ADC_X_MAX            3860u
#define TP_ADC_Y_MIN            140u
#define TP_ADC_Y_MAX            3900u

/*============================================================================*/
/*                                应用参数                                    */
/*============================================================================*/

#define COLOR_HOLD_MS           500u    /* 七色循环：每个颜色保持 500ms */
#define COLOR_COUNT             7u

#define SOS_UNIT_MS             150u    /* 摩尔斯基本单位：点=1 单位，划=3 单位 */
#define SOS_DOT_MS              (SOS_UNIT_MS * 1u)
#define SOS_DASH_MS             (SOS_UNIT_MS * 3u)
#define SOS_SYMBOL_GAP_MS       (SOS_UNIT_MS * 1u)    /* 同一字母内符号间隔 */
#define SOS_LETTER_GAP_MS       (SOS_UNIT_MS * 3u)    /* 字母之间间隔 */
#define SOS_WORD_GAP_MS         (SOS_UNIT_MS * 7u)    /* 一遍 SOS 结束后间隔 */

#define KEY_DEBOUNCE_MS         20u     /* 按键软件消抖时间 */
#define KEY_RELEASE_POLL_MS     10u     /* 等待松手的轮询周期 */

#define SAMPLE_INTERVAL_MS      2000u   /* DHT11 采样周期（手册要求 >= 2s） */
#define DHT11_POWER_ON_DELAY_MS 2000u   /* DHT11 上电后稳定时间 */

/* 调用 FromISR API 的中断优先级（必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY） */
#define APP_IRQ_PRIORITY        6u

/*-------------------- 任务优先级与栈深度（单位：字，1 字 = 4 字节）--------------------*/
#define PRIO_KEY                4u
#define PRIO_BEEP               3u
#define PRIO_UART               2u
#define PRIO_LED                2u
#define PRIO_GUI                2u
#define PRIO_SENSOR             1u

#define STACK_LED               192u
#define STACK_BEEP              192u
#define STACK_KEY               256u
#define STACK_UART              256u
#define STACK_GUI               1024u   /* emWin 初始化调用链深，需要更大的栈 */
#define STACK_SENSOR            384u

/*============================================================================*/
/*                                数据类型                                    */
/*============================================================================*/

/* 灯的模式 */
#define LED_MODE_OFF            0u      /* 全灭 */
#define LED_MODE_SINGLE         1u      /* 单色常亮（红） */
#define LED_MODE_CYCLE          2u      /* 七色循环 */
#define LED_MODE_COUNT          3u

/* 蜂鸣器命令 */
#define BEEP_CMD_STOP           0u
#define BEEP_CMD_START          1u
#define BEEP_CMD_TOGGLE         2u

/* 按键编号 */
#define KEY_ID_K1               1u
#define KEY_ID_K2               2u

/* 传感器命令 */
#define SENSOR_CMD_SAMPLE_NOW   1u

/* 屏幕事件 */
#define GUI_EVT_SWITCH          1u      /* K1 按下：切换显示模式 */
#define GUI_EVT_DATA            2u      /* 传感器：新数据到达 */
#define GUI_SCREEN_COUNT        2u      /* 0=温湿度, 1=个人信息 */

/* DHT11 读取结果 */
typedef enum
{
    DHT11_OK            = 0u,   /* 读取并校验成功 */
    DHT11_ERR_NO_ACK    = 1u,   /* 无应答 / 等待电平超时 */
    DHT11_ERR_CHECKSUM  = 2u    /* 校验和错误 */
} DHT11_Status;

typedef struct
{
    uint8_t hum_int;    /* 湿度整数部分 */
    uint8_t hum_dec;    /* 湿度小数部分 */
    uint8_t temp_int;   /* 温度整数部分 */
    uint8_t temp_dec;   /* bit7=1 表示负温度，bit6~0 为小数部分 */
    uint8_t checksum;   /* 接收到的校验字节 */
} DHT11_Data;

/* SOS 节奏表的一项：响 on_ms 毫秒，然后静默 gap_ms 毫秒 */
typedef struct
{
    uint16_t on_ms;
    uint16_t gap_ms;
} SosSeg;

/*============================================================================*/
/*                              全局对象                                      */
/*============================================================================*/

static QueueHandle_t     qKey        = NULL;   /* 按键事件队列 */
static QueueHandle_t     qUartRx     = NULL;   /* 串口接收队列 */
static QueueHandle_t     qLedCmd     = NULL;   /* 灯模式命令队列 */
static QueueHandle_t     qBeepCmd    = NULL;   /* 蜂鸣器命令队列 */
static QueueHandle_t     qSensorCmd  = NULL;   /* 传感器命令队列 */
static QueueHandle_t     qGuiEvt     = NULL;   /* 屏幕事件队列 */
static SemaphoreHandle_t mUart       = NULL;   /* 串口发送互斥量 */

/* 当前灯模式 / 蜂鸣器是否在响（分别由 Task_LED / Task_BEEP 唯一写入） */
static volatile uint8_t  g_led_mode  = LED_MODE_CYCLE;
static volatile uint8_t  g_beep_on   = 0u;

/* DHT11 最新读数（由 Task_SENSOR 写入，Task_GUI 读取） */
static DHT11_Data        g_latest;
static volatile uint8_t  g_data_valid = 0u;

/* 七色：红、绿、蓝、黄(R+G)、青(G+B)、品红(R+B)、白(R+G+B) */
static const uint16_t s_color_table[COLOR_COUNT] =
{
    LED_R_PIN,                          /* 红 */
    LED_G_PIN,                          /* 绿 */
    LED_B_PIN,                          /* 蓝 */
    LED_R_PIN | LED_G_PIN,              /* 黄 */
    LED_G_PIN | LED_B_PIN,              /* 青 */
    LED_R_PIN | LED_B_PIN,              /* 品红 */
    LED_R_PIN | LED_G_PIN | LED_B_PIN   /* 白 */
};

/* SOS 节奏：S(···) O(−−−) S(···)，最后一项的静默为词间隔 */
static const SosSeg s_sos_pattern[] =
{
    /* S */
    { SOS_DOT_MS,  SOS_SYMBOL_GAP_MS },
    { SOS_DOT_MS,  SOS_SYMBOL_GAP_MS },
    { SOS_DOT_MS,  SOS_LETTER_GAP_MS },
    /* O */
    { SOS_DASH_MS, SOS_SYMBOL_GAP_MS },
    { SOS_DASH_MS, SOS_SYMBOL_GAP_MS },
    { SOS_DASH_MS, SOS_LETTER_GAP_MS },
    /* S */
    { SOS_DOT_MS,  SOS_SYMBOL_GAP_MS },
    { SOS_DOT_MS,  SOS_SYMBOL_GAP_MS },
    { SOS_DOT_MS,  SOS_WORD_GAP_MS }
};

#define SOS_SEG_COUNT           ( sizeof(s_sos_pattern) / sizeof(s_sos_pattern[0]) )

/*============================================================================*/
/*                        DWT 精确微秒延时（72MHz）                            */
/*============================================================================*/

#define DWT_CONTROL             (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT              (*(volatile uint32_t *)0xE0001004u)
#define DEMCR                   (*(volatile uint32_t *)0xE000EDFCu)
#define DEMCR_TRCENA            (1UL << 24)
#define DWT_CYCCNTENA           (1UL << 0)

static void DWT_DelayInit(void)
{
    DEMCR |= DEMCR_TRCENA;              /* 使能 ITM/DWT 跟踪块 */
    DWT_CYCCNT = 0u;
    DWT_CONTROL |= DWT_CYCCNTENA;       /* 启动周期计数器 */
}

/* SystemCoreClock = 72MHz 时，1us = 72 个内核周期 */
static void Delay_Us(uint32_t us)
{
    uint32_t start  = DWT_CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000u);

    while ((uint32_t)(DWT_CYCCNT - start) < cycles)
    {
    }
}

/*============================================================================*/
/*                        外设初始化（LED / 蜂鸣器 / 按键）                    */
/*============================================================================*/

static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin   = LED_ALL_PINS;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_PORT, &gpio);

    GPIO_SetBits(LED_PORT, LED_ALL_PINS);   /* 上电全灭（低电平点亮） */
}

/* 按颜色掩码点亮：先全灭，再把选中的位拉低；mask = 0 表示全灭 */
static void LED_SetColor(uint16_t color_mask)
{
    GPIO_SetBits(LED_PORT, LED_ALL_PINS);
    if (color_mask != 0u)
    {
        GPIO_ResetBits(LED_PORT, color_mask);
    }
}

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);   /* 上电不响 */
}

static void BEEP_Set(uint8_t on)
{
    if (on != 0u)
    {
        GPIO_SetBits(BEEP_PORT, BEEP_PIN);     /* 高电平 -> 响 */
    }
    else
    {
        GPIO_ResetBits(BEEP_PORT, BEEP_PIN);   /* 低电平 -> 不响 */
    }
}

/* K1 / K2 的 GPIO 与 EXTI + NVIC 初始化（中断只负责投递事件，不做消抖） */
static void KEY_Config(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(KEY1_GPIO_CLK | KEY2_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);

    /* 按键按下为高电平，浮空输入即可（板上已有下拉与 RC 硬件消抖） */
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);

    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* AFIO 时钟已开，把引脚映射到 EXTI 线 */
    GPIO_EXTILineConfig(KEY1_PORT_SOURCE, KEY1_PIN_SOURCE);
    GPIO_EXTILineConfig(KEY2_PORT_SOURCE, KEY2_PIN_SOURCE);

    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;  /* 按下 -> 高电平 -> 上升沿 */
    exti.EXTI_LineCmd = ENABLE;

    exti.EXTI_Line = KEY1_EXTI_LINE;
    EXTI_Init(&exti);

    exti.EXTI_Line = KEY2_EXTI_LINE;
    EXTI_Init(&exti);

    nvic.NVIC_IRQChannelPreemptionPriority = APP_IRQ_PRIORITY;
    nvic.NVIC_IRQChannelSubPriority        = 0u;
    nvic.NVIC_IRQChannelCmd                = ENABLE;

    nvic.NVIC_IRQChannel = KEY1_IRQn;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = KEY2_IRQn;
    NVIC_Init(&nvic);
}

/* 读按键当前电平：按下返回 1 */
static uint8_t Key_IsPressed(uint8_t key_id)
{
    if (key_id == KEY_ID_K1)
    {
        return (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == Bit_SET) ? 1u : 0u;
    }
    return (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == Bit_SET) ? 1u : 0u;
}

/*============================================================================*/
/*                        USART1（发送 + 接收中断）                            */
/*============================================================================*/

static void USART1_Config(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_APB2PeriphClockCmd(DEBUG_USART_CLK | DEBUG_USART_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin   = DEBUG_USART_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = DEBUG_USART_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = DEBUG_USART_BAUDRATE;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(DEBUG_USARTx, &usart);

    nvic.NVIC_IRQChannel                   = DEBUG_USART_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = APP_IRQ_PRIORITY;
    nvic.NVIC_IRQChannelSubPriority        = 0u;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_ITConfig(DEBUG_USARTx, USART_IT_RXNE, ENABLE);  /* 接收中断 */
    USART_Cmd(DEBUG_USARTx, ENABLE);
}

/* 以下三个为底层发送函数，调用前需自行持有 mUart（或在调度器启动前调用） */
static void USART1_PutChar(char ch)
{
    while (USART_GetFlagStatus(DEBUG_USARTx, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(DEBUG_USARTx, (uint16_t)ch);
}

static void USART1_Puts(const char *str)
{
    while (*str != '\0')
    {
        USART1_PutChar(*str++);
    }
}

static void USART1_PrintUint(uint16_t val)
{
    char    buf[6];
    uint8_t i = 0u;

    if (val == 0u)
    {
        USART1_PutChar('0');
        return;
    }
    while (val > 0u)
    {
        buf[i++] = (char)('0' + (val % 10u));
        val /= 10u;
    }
    while (i > 0u)
    {
        USART1_PutChar(buf[--i]);
    }
}

/* 带互斥锁的整行打印：多任务同时上报不会互相插入字符 */
static void Log_Print(const char *str)
{
    xSemaphoreTake(mUart, portMAX_DELAY);
    USART1_Puts(str);
    xSemaphoreGive(mUart);
}

/*============================================================================*/
/*                              DHT11 单总线驱动                              */
/*============================================================================*/

static void DHT11_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);

    /* 空闲时为上拉输入，总线由上拉保持高电平 */
    gpio.GPIO_Pin   = DHT11_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &gpio);
}

/* 主机拉低总线：切换为开漏输出并输出低电平 */
static void DHT11_LineLow(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = DHT11_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &gpio);
    GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN);
}

/* 释放总线：切换为上拉输入，准备接收传感器输出 */
static void DHT11_LineRelease(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = DHT11_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &gpio);
}

static uint8_t DHT11_LineRead(void)
{
    return (GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN) == Bit_SET) ? 1u : 0u;
}

/* 等待总线变为指定电平；超时返回 0，避免死等 */
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us)
{
    uint32_t t = 0u;

    while (DHT11_LineRead() != level)
    {
        Delay_Us(1u);
        if (++t >= timeout_us)
        {
            return 0u;          /* 超时 */
        }
    }
    return 1u;
}

/* 读取一个字节，高位先发 */
static uint8_t DHT11_ReadByte(void)
{
    uint8_t byte = 0u;
    uint8_t i;

    for (i = 0u; i < 8u; i++)
    {
        /* 每位以 50~58us 低电平开始，等待其变高 */
        if (DHT11_WaitLevel(1u, 120u) == 0u)
        {
            return 0u;
        }

        /* 上升沿后 40us 采样（安全窗口 TH0 27us ~ TH1 68us 的正中）：
         *   bit0 高 23~27us，40us 时已变低 -> 读到 0
         *   bit1 高 68~74us，40us 时仍为高 -> 读到 1
         */
        Delay_Us(40u);
        byte <<= 1;
        if (DHT11_LineRead() != 0u)
        {
            byte |= 0x01u;
        }

        /* 等待本位高电平结束，与下一位低电平对齐 */
        if (DHT11_WaitLevel(0u, 120u) == 0u)
        {
            return byte;
        }
    }
    return byte;
}

/**
  * @brief  读取一次 DHT11 温湿度（时序敏感部分，调用前必须已释放总线并处于临界区内）
  */
static DHT11_Status DHT11_ReadRaw(DHT11_Data *data)
{
    uint8_t raw[5] = {0u};
    uint8_t i;

    if (data == (DHT11_Data *)0)
    {
        return DHT11_ERR_NO_ACK;
    }

    /* 等待应答：低 83us -> 高 87us -> 第 1 位数据低电平 */
    if (DHT11_WaitLevel(0u, 100u) == 0u) { return DHT11_ERR_NO_ACK; }
    if (DHT11_WaitLevel(1u, 120u) == 0u) { return DHT11_ERR_NO_ACK; }
    if (DHT11_WaitLevel(0u, 150u) == 0u) { return DHT11_ERR_NO_ACK; }

    /* 逐位读取 5 字节（40bit） */
    for (i = 0u; i < 5u; i++)
    {
        raw[i] = DHT11_ReadByte();
    }

    /* 校验和校验：低 8 位相等才有效 */
    if ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    data->hum_int  = raw[0];
    data->hum_dec  = raw[1];
    data->temp_int = raw[2];
    data->temp_dec = raw[3];
    data->checksum = raw[4];
    return DHT11_OK;
}

/**
  * @brief  对外的读取接口：20ms 起始信号用 vTaskDelay 等待（不占 CPU），
  *         释放总线之后的 us 级时序在临界区内完成，防止任务切换打断
  */
static DHT11_Status DHT11_Read(DHT11_Data *data)
{
    DHT11_Status status;

    DHT11_LineLow();                         /* 主机拉低 20ms（规格 18~30ms） */
    vTaskDelay(pdMS_TO_TICKS(20u));

    taskENTER_CRITICAL();                    /* 后续时序不能被打断 */
    DHT11_LineRelease();
    Delay_Us(30u);                           /* Tgo：主机释放总线 10~35us */
    status = DHT11_ReadRaw(data);
    taskEXIT_CRITICAL();

    return status;
}

/* 上报一次采样结果（整行一次性持有互斥锁） */
static void Print_Reading(const DHT11_Data *data, DHT11_Status status)
{
    uint8_t neg;
    uint8_t decimal;

    xSemaphoreTake(mUart, portMAX_DELAY);

    if (status == DHT11_ERR_NO_ACK)
    {
        USART1_Puts("[DHT11] Error: No Response / Timeout\r\n");
    }
    else if (status == DHT11_ERR_CHECKSUM)
    {
        USART1_Puts("[DHT11] Error: Checksum Fail\r\n");
    }
    else
    {
        neg     = (data->temp_dec & 0x80u) ? 1u : 0u;   /* bit7 为温度符号位 */
        decimal = data->temp_dec & 0x7Fu;

        USART1_Puts("[DHT11] Temp: ");
        if (neg != 0u)
        {
            USART1_PutChar('-');
        }
        USART1_PrintUint(data->temp_int);
        USART1_PutChar('.');
        USART1_PrintUint(decimal);
        USART1_Puts(" C   Humi: ");
        USART1_PrintUint(data->hum_int);
        USART1_PutChar('.');
        USART1_PrintUint(data->hum_dec);
        USART1_Puts(" %RH\r\n");
    }

    xSemaphoreGive(mUart);
}

/*============================================================================*/
/*                    ILI9341 液晶驱动（FSMC 8080 并口）                       */
/*============================================================================*/

/* ILI9341 标准初始化 Gamma 表 */
static const uint8_t s_gamma_p[15] =
{
    0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54,
    0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23, 0x0F
};

static const uint8_t s_gamma_n[15] =
{
    0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44,
    0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x24, 0x0F
};

static void ILI9341_WriteCmd(uint16_t cmd)
{
    ILI9341_CMD = cmd;
}

static void ILI9341_WriteData(uint16_t data)
{
    ILI9341_RAM = data;
}

static void ILI9341_WriteDataBuf(const uint8_t *buf, uint8_t len)
{
    uint8_t i;

    for (i = 0u; i < len; i++)
    {
        ILI9341_WriteData(buf[i]);
    }
}

/* FSMC 用到的 GPIO + FSMC 本身初始化 */
static void ILI9341_FSMC_Init(void)
{
    GPIO_InitTypeDef             gpio;
    FSMC_NORSRAMInitTypeDef      fsmc;
    FSMC_NORSRAMTimingInitTypeDef timing;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_FSMC, ENABLE);

    /* FSMC 复用推挽：D0/D1=PD14/PD15, D2/D3=PD0/PD1, D13~D15=PD8~PD10,
     * NOE=PD4, NWE=PD5, NE1=PD7, A16=PD11, D4~D12=PE7~PE15 */
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = GPIO_Pin_0  | GPIO_Pin_1  | GPIO_Pin_4  | GPIO_Pin_5  |
                    GPIO_Pin_7  | GPIO_Pin_8  | GPIO_Pin_9  | GPIO_Pin_10 |
                    GPIO_Pin_11 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_7  | GPIO_Pin_8  | GPIO_Pin_9  | GPIO_Pin_10 |
                    GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 |
                    GPIO_Pin_15;
    GPIO_Init(GPIOE, &gpio);

    /* 复位与背光是普通推挽 IO */
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin  = ILI9341_RST_PIN;
    GPIO_Init(ILI9341_RST_PORT, &gpio);
    gpio.GPIO_Pin  = ILI9341_BL_PIN;
    GPIO_Init(ILI9341_BL_PORT, &gpio);

    GPIO_SetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);   /* 复位引脚空闲为高 */
    GPIO_SetBits(ILI9341_BL_PORT,  ILI9341_BL_PIN);    /* 高电平 = 背光关 */

    /* NOR/SRAM 模式 A，16 位数据宽度；DataSetupTime 取 8 个 HCLK，稳定可靠 */
    timing.FSMC_AddressSetupTime      = 0x00;
    timing.FSMC_AddressHoldTime       = 0x00;
    timing.FSMC_DataSetupTime         = 0x08;
    timing.FSMC_BusTurnAroundDuration = 0x00;
    timing.FSMC_CLKDivision           = 0x00;
    timing.FSMC_DataLatency           = 0x00;
    timing.FSMC_AccessMode            = FSMC_AccessMode_A;

    fsmc.FSMC_Bank                 = FSMC_Bank1_NORSRAM1;
    fsmc.FSMC_DataAddressMux       = FSMC_DataAddressMux_Disable;
    fsmc.FSMC_MemoryType           = FSMC_MemoryType_SRAM;
    fsmc.FSMC_MemoryDataWidth      = FSMC_MemoryDataWidth_16b;
    fsmc.FSMC_BurstAccessMode      = FSMC_BurstAccessMode_Disable;
    fsmc.FSMC_AsynchronousWait     = FSMC_AsynchronousWait_Disable;
    fsmc.FSMC_WaitSignalPolarity   = FSMC_WaitSignalPolarity_Low;
    fsmc.FSMC_WrapMode             = FSMC_WrapMode_Disable;
    fsmc.FSMC_WaitSignalActive     = FSMC_WaitSignalActive_BeforeWaitState;
    fsmc.FSMC_WriteOperation       = FSMC_WriteOperation_Enable;
    fsmc.FSMC_WaitSignal           = FSMC_WaitSignal_Disable;
    fsmc.FSMC_ExtendedMode         = FSMC_ExtendedMode_Disable;
    fsmc.FSMC_WriteBurst           = FSMC_WriteBurst_Disable;
    fsmc.FSMC_ReadWriteTimingStruct = &timing;
    fsmc.FSMC_WriteTimingStruct     = &timing;

    FSMC_NORSRAMInit(&fsmc);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/* 液晶硬复位 + ILI9341 初始化序列（由 GUI_Init 间接调用） */
static void ILI9341_Init(void)
{
    ILI9341_FSMC_Init();

    GPIO_SetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);
    vTaskDelay(5u);
    GPIO_ResetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);   /* 低电平复位有效 */
    vTaskDelay(20u);
    GPIO_SetBits(ILI9341_RST_PORT, ILI9341_RST_PIN);
    vTaskDelay(120u);

    /* 电源控制 */
    ILI9341_WriteCmd(0xCF); ILI9341_WriteData(0x00); ILI9341_WriteData(0x83); ILI9341_WriteData(0x30);
    ILI9341_WriteCmd(0xED); ILI9341_WriteData(0x64); ILI9341_WriteData(0x03); ILI9341_WriteData(0x12); ILI9341_WriteData(0x81);
    ILI9341_WriteCmd(0xE8); ILI9341_WriteData(0x85); ILI9341_WriteData(0x01); ILI9341_WriteData(0x00); ILI9341_WriteData(0x34); ILI9341_WriteData(0x03);
    ILI9341_WriteCmd(0xCB); ILI9341_WriteData(0x20); ILI9341_WriteData(0x11); ILI9341_WriteData(0x13); ILI9341_WriteData(0x2E);
    ILI9341_WriteCmd(0xF7); ILI9341_WriteData(0x20);
    ILI9341_WriteCmd(0xEA); ILI9341_WriteData(0x00); ILI9341_WriteData(0x00);

    ILI9341_WriteCmd(0xC0); ILI9341_WriteData(0x1B);              /* PWCTR1 */
    ILI9341_WriteCmd(0xC1); ILI9341_WriteData(0x12);              /* PWCTR2 */
    ILI9341_WriteCmd(0xC5); ILI9341_WriteData(0x26); ILI9341_WriteData(0x28);  /* VMCTR1 */
    ILI9341_WriteCmd(0xC7); ILI9341_WriteData(0x57);              /* VMCTR2 */

    ILI9341_WriteCmd(0x36); ILI9341_WriteData(0x48);              /* MADCTL：竖屏 + BGR */
    ILI9341_WriteCmd(0x3A); ILI9341_WriteData(0x55);              /* 16bit / RGB565 */

    ILI9341_WriteCmd(0xB1); ILI9341_WriteData(0x00); ILI9341_WriteData(0x1B);
    ILI9341_WriteCmd(0xB6); ILI9341_WriteData(0x0A); ILI9341_WriteData(0x82); ILI9341_WriteData(0x27); ILI9341_WriteData(0x00);
    ILI9341_WriteCmd(0xF2); ILI9341_WriteData(0x00);              /* 关闭 3Gamma */
    ILI9341_WriteCmd(0x26); ILI9341_WriteData(0x01);              /* Gamma 曲线 1 */

    ILI9341_WriteCmd(0xE0); ILI9341_WriteDataBuf(s_gamma_p, 15);
    ILI9341_WriteCmd(0xE1); ILI9341_WriteDataBuf(s_gamma_n, 15);

    ILI9341_WriteCmd(0x11);                    /* Sleep Out */
    vTaskDelay(120u);
    ILI9341_WriteCmd(0x29);                    /* Display On */
    vTaskDelay(30u);

    GPIO_ResetBits(ILI9341_BL_PORT, ILI9341_BL_PIN);   /* 低电平 -> 背光点亮 */
}

/*============================================================================*/
/*                    STemWin 显示驱动对接（FlexColor）                        */
/*============================================================================*/

static void LcdWriteReg(U16 Data)
{
    ILI9341_CMD = Data;
}

static void LcdWriteData(U16 Data)
{
    ILI9341_RAM = Data;
}

static void LcdWriteDataMultiple(U16 *pData, int NumItems)
{
    while (NumItems--)
    {
        ILI9341_RAM = *pData++;
    }
}

static void LcdReadDataMultiple(U16 *pData, int NumItems)
{
    /* ILI9341 读回的第一个数据是无效数据，交给 NumDummyReads=2 处理 */
    while (NumItems--)
    {
        *pData++ = ILI9341_RAM;
    }
}

/* 由 STemWin 库在 GUI_Init() 中调用 */
void LCD_X_Config(void)
{
    GUI_DEVICE       *pDevice;
    CONFIG_FLEXCOLOR  Config  = {0};
    GUI_PORT_API      PortAPI = {0};

    pDevice = GUI_DEVICE_CreateAndLink(GUIDRV_FLEXCOLOR, GUICC_565, 0, 0);

    LCD_SetSizeEx(0, ILI9341_XSIZE, ILI9341_YSIZE);
    LCD_SetVSizeEx(0, ILI9341_XSIZE, ILI9341_YSIZE);

    Config.FirstCOM       = 0;
    Config.FirstSEG       = 0;
    Config.Orientation    = GUI_MIRROR_Y | GUI_MIRROR_X;  /* 野火例程的竖屏方向 */
    Config.NumDummyReads  = 2;
    GUIDRV_FlexColor_Config(pDevice, &Config);

    PortAPI.pfWrite16_A0       = LcdWriteReg;
    PortAPI.pfWrite16_A1       = LcdWriteData;
    PortAPI.pfWriteM16_A1      = LcdWriteDataMultiple;
    PortAPI.pfReadM16_A1       = LcdReadDataMultiple;
    GUIDRV_FlexColor_SetFunc(pDevice, &PortAPI,
                             GUIDRV_FLEXCOLOR_F66709,
                             GUIDRV_FLEXCOLOR_M16C0B16);
}

int LCD_X_DisplayDriver(unsigned LayerIndex, unsigned Cmd, void *pData)
{
    int r = -1;

    (void)LayerIndex;
    (void)pData;

    switch (Cmd)
    {
    case LCD_X_INITCONTROLLER:
        ILI9341_Init();
        r = 0;
        break;

    default:
        break;
    }
    return r;
}

/*============================================================================*/
/*                    XPT2046 触摸屏驱动（模拟 SPI）                           */
/*============================================================================*/

/* 模拟 SPI 初始化：CLK/MOSI/CS 推挽输出，MISO/PENIRQ 上拉输入 */
static void TP_SPI_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE | RCC_APB2Periph_GPIOD, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = TP_CLK_PIN | TP_MOSI_PIN;
    GPIO_Init(TP_CLK_PORT, &gpio);

    gpio.GPIO_Pin   = TP_CS_PIN;
    GPIO_Init(TP_CS_PORT, &gpio);

    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Pin   = TP_MISO_PIN;
    GPIO_Init(TP_MISO_PORT, &gpio);

    gpio.GPIO_Pin   = TP_IRQ_PIN;
    GPIO_Init(TP_IRQ_PORT, &gpio);

    TP_CS_DESELECT();
    TP_CLK_LOW();
}

/* 读某个通道的 12 位 ADC 值（XPT2046 时序：DIN 上升沿锁存，DOUT 下降沿移出）
 * 完整周期 = 8 位命令 + 1 个 BUSY 空时钟 + 12 位数据 + 3 位补时钟 */
static uint16_t TP_ReadAdc(uint8_t channel)
{
    uint16_t value = 0u;
    uint8_t  i;

    TP_CS_SELECT();
    Delay_Us(2u);

    /* 8 位通道命令：上升沿锁存 DIN */
    for (i = 0u; i < 8u; i++)
    {
        if ((channel & 0x80u) != 0u) { TP_MOSI_HIGH(); }
        else                         { TP_MOSI_LOW();  }
        channel <<= 1;
        TP_CLK_LOW();  Delay_Us(2u);
        TP_CLK_HIGH(); Delay_Us(2u);
    }

    /* 1 个 BUSY 空时钟 */
    TP_CLK_LOW();  Delay_Us(2u);
    TP_CLK_HIGH(); Delay_Us(2u);

    /* 12 位数据：下降沿后读 MISO */
    for (i = 0u; i < 12u; i++)
    {
        TP_CLK_LOW();
        Delay_Us(2u);
        value <<= 1;
        if (TP_MISO_READ() != Bit_RESET) { value |= 0x01u; }
        TP_CLK_HIGH();
        Delay_Us(2u);
    }

    /* 补 3 个时钟凑够 24 个周期 */
    for (i = 0u; i < 3u; i++)
    {
        TP_CLK_LOW();  Delay_Us(2u);
        TP_CLK_HIGH(); Delay_Us(2u);
    }

    TP_CS_DESELECT();
    return (value & 0x0FFFu);
}

/* 中值滤波：连采 5 次去极值取中间，抑制电阻屏抖动 */
static uint16_t TP_ReadAdc_Filtered(uint8_t channel)
{
    uint16_t buf[5];
    uint16_t tmp;
    uint8_t  i, j;

    for (i = 0u; i < 5u; i++)
    {
        buf[i] = TP_ReadAdc(channel);
    }
    for (i = 0u; i < 5u; i++)
    {
        for (j = i + 1u; j < 5u; j++)
        {
            if (buf[i] > buf[j])
            {
                tmp = buf[i]; buf[i] = buf[j]; buf[j] = tmp;
            }
        }
    }
    return buf[2];
}

/*-------------------- STemWin 触摸底层接口（库回调）--------------------*/
/* 野火例程里 MeasureX 取 Y 通道、MeasureY 取 X 通道，配合屏幕方向交叉 */

void GUI_TOUCH_X_ActivateX(void) { }
void GUI_TOUCH_X_ActivateY(void) { }

/* emWin 约定：未触摸时返回 0（PENIRQ 高），库据此判定松开 */
int GUI_TOUCH_X_MeasureX(void)
{
    if (TP_PEN_PRESSED())
    {
        return (int)TP_ReadAdc_Filtered(TP_CH_Y);
    }
    return 0;
}

int GUI_TOUCH_X_MeasureY(void)
{
    if (TP_PEN_PRESSED())
    {
        return (int)TP_ReadAdc_Filtered(TP_CH_X);
    }
    return 0;
}

/*============================================================================*/
/*                        功能1：七色闪烁状态（Task_LED）                      */
/*============================================================================*/

static void Task_LED(void *pvParameters)
{
    uint8_t mode = LED_MODE_CYCLE;
    uint8_t idx  = 0u;
    uint8_t cmd;

    (void)pvParameters;

    LED_SetColor(s_color_table[0]);      /* 上电默认进入七色循环 */

    for (;;)
    {
        /* 等命令最多 500ms：超时即为一个颜色周期，到点切换下一色 */
        if (xQueueReceive(qLedCmd, &cmd, pdMS_TO_TICKS(COLOR_HOLD_MS)) == pdTRUE)
        {
            mode = cmd;
            idx  = 0u;

            if (mode == LED_MODE_OFF)
            {
                LED_SetColor(0u);
            }
            else if (mode == LED_MODE_SINGLE)
            {
                LED_SetColor(LED_R_PIN);
            }
            else
            {
                LED_SetColor(s_color_table[0]);
            }
            g_led_mode = mode;
        }
        else if (mode == LED_MODE_CYCLE)
        {
            idx = (uint8_t)((idx + 1u) % COLOR_COUNT);
            LED_SetColor(s_color_table[idx]);
        }
    }
}

/*============================================================================*/
/*                        功能2：蜂鸣器 SOS 节奏（Task_BEEP）                   */
/*============================================================================*/

/* 处理蜂鸣器命令，返回新的运行状态 */
static uint8_t Beep_ApplyCmd(uint8_t cmd, uint8_t running)
{
    if (cmd == BEEP_CMD_STOP)
    {
        return 0u;
    }
    if (cmd == BEEP_CMD_START)
    {
        return 1u;
    }
    if (cmd == BEEP_CMD_TOGGLE)
    {
        return (running == 0u) ? 1u : 0u;
    }
    return running;
}

static void Task_BEEP(void *pvParameters)
{
    uint8_t         running = 0u;
    uint8_t         idx     = 0u;
    uint8_t         cmd;
    const SosSeg   *seg;

    (void)pvParameters;

    BEEP_Set(0u);

    for (;;)
    {
        if (running == 0u)
        {
            /* 空闲：一直等启动命令 */
            if (xQueueReceive(qBeepCmd, &cmd, portMAX_DELAY) == pdTRUE)
            {
                running = Beep_ApplyCmd(cmd, running);
                idx     = 0u;
                g_beep_on = running;
            }
            continue;
        }

        seg = &s_sos_pattern[idx];

        /* 响：等待期间仍可接收命令，实现随时打断 */
        BEEP_Set(1u);
        if (xQueueReceive(qBeepCmd, &cmd, pdMS_TO_TICKS(seg->on_ms)) == pdTRUE)
        {
            running = Beep_ApplyCmd(cmd, running);
            g_beep_on = running;
        }
        if (running == 0u)
        {
            BEEP_Set(0u);
            continue;
        }

        /* 静默：符号间隔 / 字母间隔 / 词间隔 */
        BEEP_Set(0u);
        if (xQueueReceive(qBeepCmd, &cmd, pdMS_TO_TICKS(seg->gap_ms)) == pdTRUE)
        {
            running = Beep_ApplyCmd(cmd, running);
            g_beep_on = running;
        }
        if (running == 0u)
        {
            continue;
        }

        idx = (uint8_t)((idx + 1u) % SOS_SEG_COUNT);
    }
}

/*============================================================================*/
/*                    功能3：K1/K2 按键（中断 + 任务消抖）                      */
/*============================================================================*/

static void Task_KEY(void *pvParameters)
{
    uint8_t key;
    uint8_t evt;
    uint8_t cmd;

    (void)pvParameters;

    for (;;)
    {
        if (xQueueReceive(qKey, &key, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        /* 软件消抖：延时 20ms 后再确认电平，仍为按下才认为是有效按键 */
        vTaskDelay(pdMS_TO_TICKS(KEY_DEBOUNCE_MS));
        if (Key_IsPressed(key) == 0u)
        {
            continue;                   /* 抖动，丢弃 */
        }

        /* 等松手，避免一次按下触发多次 */
        while (Key_IsPressed(key) != 0u)
        {
            vTaskDelay(pdMS_TO_TICKS(KEY_RELEASE_POLL_MS));
        }

        if (key == KEY_ID_K1)
        {
            /* K1：切换屏幕显示模式（温湿度 <-> 个人信息）
             * RGB 灯模式仍可用串口命令 '0'/'1'/'2' 切换 */
            evt = GUI_EVT_SWITCH;
            xQueueSend(qGuiEvt, &evt, portMAX_DELAY);
            Log_Print("[K1] Switch screen mode\r\n");
        }
        else
        {
            /* K2：启动 / 停止 SOS */
            cmd = BEEP_CMD_TOGGLE;
            xQueueSend(qBeepCmd, &cmd, portMAX_DELAY);
            Log_Print("[K2] BEEP -> SOS TOGGLE\r\n");
        }
    }
}

/*============================================================================*/
/*                    功能4：串口回显 char + 命令解析（Task_UART）               */
/*============================================================================*/

static void Task_UART(void *pvParameters)
{
    char    ch;
    uint8_t cmd;

    (void)pvParameters;

    for (;;)
    {
        if (xQueueReceive(qUartRx, &ch, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        /* 回显：把收到的 char 原样发回 */
        xSemaphoreTake(mUart, portMAX_DELAY);
        USART1_PutChar(ch);
        xSemaphoreGive(mUart);

        /* 命令解析 */
        switch (ch)
        {
            case '0':   /* 单色常亮（红） */
                cmd = LED_MODE_SINGLE;
                xQueueSend(qLedCmd, &cmd, portMAX_DELAY);
                Log_Print("\r\n[UART] LED -> SINGLE(RED)\r\n");
                break;

            case '1':   /* 全灭 */
                cmd = LED_MODE_OFF;
                xQueueSend(qLedCmd, &cmd, portMAX_DELAY);
                Log_Print("\r\n[UART] LED -> OFF\r\n");
                break;

            case '2':   /* 七色循环 */
                cmd = LED_MODE_CYCLE;
                xQueueSend(qLedCmd, &cmd, portMAX_DELAY);
                Log_Print("\r\n[UART] LED -> 7-COLOR CYCLE\r\n");
                break;

            case '3':   /* 开始 SOS */
                cmd = BEEP_CMD_START;
                xQueueSend(qBeepCmd, &cmd, portMAX_DELAY);
                Log_Print("\r\n[UART] BEEP -> SOS START\r\n");
                break;

            case '4':   /* 停止 SOS */
                cmd = BEEP_CMD_STOP;
                xQueueSend(qBeepCmd, &cmd, portMAX_DELAY);
                Log_Print("\r\n[UART] BEEP -> SOS STOP\r\n");
                break;

            case '5':   /* 立即采样一次 */
                cmd = SENSOR_CMD_SAMPLE_NOW;
                xQueueSend(qSensorCmd, &cmd, portMAX_DELAY);
                Log_Print("\r\n[UART] DHT11 -> SAMPLE NOW\r\n");
                break;

            case 'h':
            case 'H':
            case '?':
                Log_Print("\r\n---- COMMAND HELP ----\r\n"
                          "0 : RGB single color (RED)\r\n"
                          "1 : RGB all off\r\n"
                          "2 : RGB 7-color cycle (500ms each)\r\n"
                          "3 : BEEP start SOS\r\n"
                          "4 : BEEP stop\r\n"
                          "5 : DHT11 sample now\r\n"
                          "h : print this help\r\n"
                          "K1: switch screen     K2: start/stop SOS\r\n");
                break;

            default:
                break;
        }
    }
}

/*============================================================================*/
/*                    功能5：采样 + 串口上报（Task_SENSOR）                     */
/*============================================================================*/

static void Task_SENSOR(void *pvParameters)
{
    DHT11_Data   data;
    DHT11_Status status;
    uint8_t      cmd;
    TickType_t   last_sample;

    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(DHT11_POWER_ON_DELAY_MS));  /* DHT11 上电需稳定 2s */
    last_sample = xTaskGetTickCount();

    for (;;)
    {
        /* 每 2s 采样一次；收到「立即采样」命令时提前采样（但仍保证间隔 >= 2s） */
        if (xQueueReceive(qSensorCmd, &cmd, pdMS_TO_TICKS(SAMPLE_INTERVAL_MS)) == pdTRUE)
        {
            if ((TickType_t)(xTaskGetTickCount() - last_sample) < pdMS_TO_TICKS(SAMPLE_INTERVAL_MS))
            {
                continue;               /* 距上次采样不足 2s，忽略该请求 */
            }
        }

        status = DHT11_Read(&data);
        Print_Reading(&data, status);

        /* 校验成功则更新全局读数，并通知 GUI 刷新温湿度页面 */
        if (status == DHT11_OK)
        {
            taskENTER_CRITICAL();
            g_latest      = data;
            g_data_valid  = 1u;
            taskEXIT_CRITICAL();

            cmd = GUI_EVT_DATA;
            xQueueSend(qGuiEvt, &cmd, 0u);   /* 队列满则丢弃，不影响采样 */
        }

        last_sample = xTaskGetTickCount();
    }
}

/*============================================================================*/
/*                        新增：STemWin 屏幕显示任务                          */
/*============================================================================*/

/* 画一屏：screen=0 温湿度，screen=1 个人信息 */
static void GUI_DrawScreen(uint8_t screen)
{
    DHT11_Data snapshot;
    uint8_t    valid;
    uint8_t    temp_dec;
    uint8_t    hum_dec;

    GUI_SetBkColor(GUI_BLACK);
    GUI_Clear();

    /* 标题 */
    GUI_SetFont(&GUI_Font24_1);
    GUI_SetColor(GUI_CYAN);
    if (screen == 0u)
    {
        GUI_DispStringAt("ENV MONITOR", 20, 16);
    }
    else
    {
        GUI_DispStringAt("MY PROFILE", 20, 16);
    }

    GUI_SetColor(GUI_WHITE);
    GUI_DrawHLine(52, 10, 220);

    if (screen == 0u)
    {
        GUI_SetFont(&GUI_Font16_1);

        taskENTER_CRITICAL();
        valid = g_data_valid;
        if (valid != 0u)
        {
            snapshot = g_latest;
        }
        taskEXIT_CRITICAL();

        GUI_SetColor(GUI_WHITE);
        GUI_DispStringAt("TEMP :", 20, 80);
        GUI_DispStringAt("HUMI :", 20, 140);

        if (valid == 0u)
        {
            GUI_SetColor(GUI_YELLOW);
            GUI_DispStringAt("Waiting for sensor ...", 20, 210);
        }
        else
        {
            temp_dec = snapshot.temp_dec & 0x7Fu;   /* bit7 是符号位 */
            hum_dec  = snapshot.hum_dec;

            GUI_SetColor(GUI_RED);
            GUI_DispDecAt(snapshot.temp_int, 100, 80, 2);
            GUI_DispStringAt(".", 122, 80);
            GUI_DispDecAt(temp_dec, 132, 80, 1);
            GUI_DispStringAt(" C", 146, 80);

            GUI_SetColor(GUI_GREEN);
            GUI_DispDecAt(snapshot.hum_int, 100, 140, 2);
            GUI_DispStringAt(".", 122, 140);
            GUI_DispDecAt(hum_dec, 132, 140, 1);
            GUI_DispStringAt(" %", 146, 140);
        }
    }
    else
    {
        GUI_SetFont(&GUI_Font16_1);
        GUI_SetColor(GUI_WHITE);
        GUI_DispStringAt("NAME  : SUI JINHUI",   18, 80);
        GUI_DispStringAt("CLASS : 24 YINGWU 2",  18, 120);
        GUI_DispStringAt("ID    : 249051191054", 18, 160);
        GUI_SetColor(GUI_YELLOW);
        GUI_DispStringAt("STUDENT INFORMATION",  18, 220);
    }

    GUI_SetFont(&GUI_Font6x8);
    GUI_SetColor(GUI_WHITE);
    GUI_DispStringAt("TOUCH/K1: switch screen  K2: SOS  115200", 10, 300);
}

static void Task_GUI(void *pvParameters)
{
    uint8_t         evt;
    uint8_t         screen = 0u;       /* 上电显示温湿度页面 */
    GUI_PID_STATE   touch_state;
    uint8_t         last_pressed = 0u; /* 上次触摸状态，用于检测按下沿 */

    (void)pvParameters;

    TP_SPI_Init();          /* 初始化 XPT2046 模拟 SPI 引脚 */
    GUI_Init();             /* 内部调用 LCD_X_DisplayDriver -> ILI9341_Init() */

    /* 默认校准：把触摸 ADC 物理值线性映射到屏幕像素（无需上电手点校准） */
    GUI_TOUCH_Calibrate(GUI_COORD_X, 0, ILI9341_XSIZE - 1, TP_ADC_X_MIN, TP_ADC_X_MAX);
    GUI_TOUCH_Calibrate(GUI_COORD_Y, 0, ILI9341_YSIZE - 1, TP_ADC_Y_MIN, TP_ADC_Y_MAX);

    GUI_DrawScreen(screen);

    for (;;)
    {
        /* 10ms 超时：既能收队列事件，又能周期性扫描触摸 */
        if (xQueueReceive(qGuiEvt, &evt, pdMS_TO_TICKS(10u)) == pdTRUE)
        {
            if (evt == GUI_EVT_SWITCH)
            {
                screen = (uint8_t)((screen + 1u) % GUI_SCREEN_COUNT);
            }
            /* 收到切换事件或新采样数据都重画当前页 */
            GUI_DrawScreen(screen);
        }

        /* 周期喂触摸扫描（emWin 要求 10~20ms 调用一次） */
        GUI_TOUCH_Exec();

        /* 检测"按下"上升沿：点一下切一屏，长按不重复切 */
        GUI_TOUCH_GetState(&touch_state);
        if ((touch_state.Pressed != 0u) && (last_pressed == 0u))
        {
            screen = (uint8_t)((screen + 1u) % GUI_SCREEN_COUNT);
            GUI_DrawScreen(screen);
        }
        last_pressed = touch_state.Pressed;
    }
}

/*============================================================================*/
/*                              中断服务函数                                  */
/*============================================================================*/

/* K1(PA0) 上升沿：只投递事件，消抖交给 Task_KEY */
void EXTI0_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t    key = KEY_ID_K1;

    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
        xQueueSendFromISR(qKey, &key, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* K2(PC13) 上升沿：只投递事件，消抖交给 Task_KEY */
void EXTI15_10_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t    key = KEY_ID_K2;

    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
        xQueueSendFromISR(qKey, &key, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* USART1 接收中断：把收到的 char 投递给 Task_UART（回显与命令解析都在任务里） */
void USART1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    char       ch;

    if (USART_GetITStatus(DEBUG_USARTx, USART_IT_RXNE) != RESET)
    {
        ch = (char)USART_ReceiveData(DEBUG_USARTx);   /* 读 DR 同时清除 RXNE/ORE */
        xQueueSendFromISR(qUartRx, &ch, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/*============================================================================*/
/*                              FreeRTOS 钩子                                 */
/*============================================================================*/

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/*============================================================================*/
/*                                  主程序                                    */
/*============================================================================*/

int main(void)
{
    /* STemWin 库在 GUI_Init() 内部要读 CRC 模块做校验，必须先开 CRC 时钟，
     * 否则 GUI_Init() 会卡死在库内部，LCD 永远点不亮（屏幕全黑） */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_CRC, ENABLE);

    /* FreeRTOS 要求全部 4 位都用作抢占优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    DWT_DelayInit();        /* DHT11 用的 us 级精确延时 */
    LED_GPIO_Config();
    BEEP_GPIO_Config();
    KEY_Config();
    USART1_Config();
    DHT11_Init();

    /* 创建队列与互斥量 */
    qKey       = xQueueCreate(8u,  sizeof(uint8_t));
    qUartRx    = xQueueCreate(64u, sizeof(char));
    qLedCmd    = xQueueCreate(4u,  sizeof(uint8_t));
    qBeepCmd   = xQueueCreate(4u,  sizeof(uint8_t));
    qSensorCmd = xQueueCreate(4u,  sizeof(uint8_t));
    qGuiEvt    = xQueueCreate(8u,  sizeof(uint8_t));
    mUart      = xSemaphoreCreateMutex();

    if ((qKey == NULL) || (qUartRx == NULL) || (qLedCmd == NULL) ||
        (qBeepCmd == NULL) || (qSensorCmd == NULL) || (qGuiEvt == NULL) ||
        (mUart == NULL))
    {
        while (1)
        {
        }
    }

    /* 创建六个任务（原五个功能 + 屏幕显示） */
    xTaskCreate(Task_LED,    "LED",    STACK_LED,    NULL, PRIO_LED,    NULL);
    xTaskCreate(Task_BEEP,   "BEEP",   STACK_BEEP,   NULL, PRIO_BEEP,   NULL);
    xTaskCreate(Task_KEY,    "KEY",    STACK_KEY,    NULL, PRIO_KEY,    NULL);
    xTaskCreate(Task_UART,   "UART",   STACK_UART,   NULL, PRIO_UART,   NULL);
    xTaskCreate(Task_SENSOR, "SENSOR", STACK_SENSOR, NULL, PRIO_SENSOR, NULL);
    xTaskCreate(Task_GUI,    "GUI",    STACK_GUI,    NULL, PRIO_GUI,    NULL);

    /* 启动横幅（此时调度器未启动，直接发送即可） */
    USART1_Puts("\r\n========================================\r\n");
    USART1_Puts("  FreeRTOS v9.0.0  5-Functions + STemWin LCD\r\n");
    USART1_Puts("  UART: USART1 115200-8-N-1 (PA9/PA10)\r\n");
    USART1_Puts("  LED : PB5/PB0/PB1   BEEP: PA8\r\n");
    USART1_Puts("  K1 / TOUCH: switch screen   K2: SOS toggle\r\n");
    USART1_Puts("  LCD : ILI9341 240x320    DHT11: PE6\r\n");
    USART1_Puts("  send 'h' for help\r\n");
    USART1_Puts("========================================\r\n");

    vTaskStartScheduler();

    /* 只有内存不足时才会走到这里 */
    for (;;)
    {
    }
}
