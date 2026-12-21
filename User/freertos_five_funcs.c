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

/*-------------------- MPU6050 IMU（软件 I2C）--------------------*/
/* PB6=SCL / PB7=SDA，与板上 EEPROM(0x50) 共线不冲突，MPU 地址 0x68（AD0 接地） */
#define MPU_I2C_CLK             RCC_APB2Periph_GPIOB
#define MPU_I2C_PORT            GPIOB
#define MPU_I2C_SCL_PIN         GPIO_Pin_6
#define MPU_I2C_SDA_PIN         GPIO_Pin_7

#define MPU_ADDR                0x68u
#define MPU_REG_PWR_MGMT_1      0x6Bu
#define MPU_REG_SMPLRT_DIV      0x19u
#define MPU_REG_CONFIG          0x1Au
#define MPU_REG_ACCEL_CONFIG    0x1Cu
#define MPU_REG_ACCEL_XOUT_H    0x3Bu
#define MPU_REG_WHO_AM_I        0x75u

/* 开漏输出配合模块上拉 */
#define SCL_HIGH()              GPIO_SetBits(MPU_I2C_PORT,   MPU_I2C_SCL_PIN)
#define SCL_LOW()               GPIO_ResetBits(MPU_I2C_PORT, MPU_I2C_SCL_PIN)
#define SDA_HIGH()              GPIO_SetBits(MPU_I2C_PORT,   MPU_I2C_SDA_PIN)
#define SDA_LOW()               GPIO_ResetBits(MPU_I2C_PORT, MPU_I2C_SDA_PIN)
#define SDA_READ()              GPIO_ReadInputDataBit(MPU_I2C_PORT, MPU_I2C_SDA_PIN)

/*-------------------- 计步参数（中值滤波 + 峰峰值检测）--------------------*/
/* ±2g 量程下 1g = 16384 LSB */
#define PEDO_1G_LSB             16384u
#define PEDO_SAMPLE_MS          20u                    /* 采样周期 50Hz */
/* 5 点中值滤波：滤掉软件 I2C 偶发野值尖峰（乱跳主因之一） */
#define PEDO_MEDIAN_N           5u
/* 峰峰值阈值 0.6g：窗口内加速度模长 max-min 超过它才算一次晃动。
 * 静止时中值滤波后波动 <0.1g，绝不会触发；重力基线偏置被自然抵消 */
#define PEDO_MOTION_LSB         ((PEDO_1G_LSB * 6u) / 10u)
/* 野值剔除：模长超出 [0.25g, 4g] 视为读错，直接丢弃 */
#define PEDO_MAG_MIN            (PEDO_1G_LSB / 4u)
#define PEDO_MAG_MAX            (PEDO_1G_LSB * 4u)
#define PEDO_COOLDOWN_MS        900u                  /* 计一步后的冷却时间，期间不重复计 */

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
#define PRIO_PEDO               1u

#define STACK_LED               192u
#define STACK_BEEP              192u
#define STACK_KEY               256u
#define STACK_UART              256u
#define STACK_GUI               1024u   /* emWin 初始化调用链深，需要更大的栈 */
#define STACK_SENSOR            384u
#define STACK_PEDO              256u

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
#define GUI_EVT_SWITCH          1u      /* K1/触摸：切换显示页面 */
#define GUI_EVT_DATA            2u      /* 传感器：新数据到达 */
#define GUI_EVT_STEP            3u      /* 计步：步数更新 */
#define GUI_SCREEN_COUNT        3u      /* 0=温湿度, 1=个人信息, 2=步数 */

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

/* 步数（由 Task_PEDO 唯一写入，Task_GUI / 串口读取） */
static volatile uint32_t g_steps = 0u;
static volatile uint8_t  g_mpu_ok    = 0u;    /* MPU6050 在线标志（诊断用） */
static volatile uint32_t g_acc_x100  = 100u;  /* 实时合加速度模长，单位 0.01g，静止约 100 */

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
                          "K1: cycle 3 pages    K2: start/stop SOS\r\n"
                          "TAP anywhere on screen to switch page\r\n");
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
/*                新增功能6：MPU6050 计步（Task_PEDO）                          */
/*  软件 I2C(PB6/PB7) 读加速度 -> 模长峰值检测 + 静默重武装                     */
/*  保证"晃一下只计一步"：触发一次后锁定，直到持续安静 200ms 才允许再触发        */
/*============================================================================*/

/* 软件 I2C 引脚初始化（开漏输出，靠模块上的上拉电阻） */
static void MPU_I2C_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(MPU_I2C_CLK, ENABLE);

    GPIO_SetBits(MPU_I2C_PORT, MPU_I2C_SCL_PIN | MPU_I2C_SDA_PIN);  /* 先释放总线 */

    gpio.GPIO_Pin   = MPU_I2C_SCL_PIN | MPU_I2C_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_I2C_PORT, &gpio);
}

static void I2C_Stop(void);      /* 前向声明：BusRecovery 末尾发 STOP 用 */

/* 总线恢复：若 SDA 被从机拉死（上电/复位期间残留），发最多 9 个 SCL 脉冲释放 */
static void I2C_BusRecovery(void)
{
    uint8_t i;

    SDA_HIGH();
    SCL_HIGH();
    Delay_Us(2u);
    if (SDA_READ() == Bit_RESET)
    {
        for (i = 0u; i < 9u; i++)
        {
            SCL_LOW();
            Delay_Us(2u);
            SCL_HIGH();
            Delay_Us(2u);
            if (SDA_READ() != Bit_RESET) { break; }
        }
    }
    I2C_Stop();
}

/* 32 位整数平方根（牛顿法逐位逼近），用于把模长平方换算成 g 值 */
static uint32_t Isqrt32(uint32_t x)
{
    uint32_t res = 0u;
    uint32_t bit = 1u << 30;

    while (bit > x)
    {
        bit >>= 2;
    }
    while (bit != 0u)
    {
        if (x >= (res + bit))
        {
            x -= (res + bit);
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* 5 点中值滤波：对一组样本排序取中间值，滤掉孤立野值尖峰 */
static uint32_t Median5(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
    uint32_t v[PEDO_MEDIAN_N] = {a, b, c, d, e};
    uint8_t  i, j;
    uint32_t t;

    for (i = 0u; i < (PEDO_MEDIAN_N - 1u); i++)
    {
        for (j = (uint8_t)(i + 1u); j < PEDO_MEDIAN_N; j++)
        {
            if (v[i] > v[j])
            {
                t = v[i]; v[i] = v[j]; v[j] = t;
            }
        }
    }
    return v[PEDO_MEDIAN_N / 2u];
}

static void I2C_Start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    Delay_Us(2u);
    SDA_LOW();        /* SCL 高时 SDA 下降沿 = START */
    Delay_Us(2u);
    SCL_LOW();
}

static void I2C_Stop(void)
{
    SDA_LOW();
    SCL_HIGH();
    Delay_Us(2u);
    SDA_HIGH();       /* SCL 高时 SDA 上升沿 = STOP */
    Delay_Us(2u);
}

/* 返回 0 = ACK，1 = NAK */
static uint8_t I2C_WaitAck(void)
{
    uint8_t nak;

    SDA_HIGH();       /* 释放 SDA，让从机驱动 */
    Delay_Us(2u);
    SCL_HIGH();
    Delay_Us(2u);
    nak = (SDA_READ() != Bit_RESET) ? 1u : 0u;
    SCL_LOW();
    Delay_Us(2u);
    return nak;
}

static void I2C_SendByte(uint8_t b)
{
    uint8_t i;

    for (i = 0u; i < 8u; i++)
    {
        if ((b & 0x80u) != 0u) { SDA_HIGH(); }
        else                   { SDA_LOW();  }
        Delay_Us(2u);
        SCL_HIGH();
        Delay_Us(2u);
        SCL_LOW();
        Delay_Us(2u);
        b <<= 1;
    }
}

static uint8_t I2C_ReadByte(void)
{
    uint8_t i;
    uint8_t b = 0u;

    SDA_HIGH();       /* 释放 SDA */
    for (i = 0u; i < 8u; i++)
    {
        SCL_HIGH();
        Delay_Us(2u);
        b <<= 1;
        if (SDA_READ() != Bit_RESET) { b |= 1u; }
        SCL_LOW();
        Delay_Us(2u);
    }
    return b;
}

static void I2C_SendAck(void)
{
    SDA_LOW();        /* 主机拉低 = ACK */
    Delay_Us(2u);
    SCL_HIGH();
    Delay_Us(2u);
    SCL_LOW();
    SDA_HIGH();
    Delay_Us(2u);
}

static void I2C_SendNak(void)
{
    SDA_HIGH();       /* 释放 = NAK */
    Delay_Us(2u);
    SCL_HIGH();
    Delay_Us(2u);
    SCL_LOW();
    Delay_Us(2u);
}

/* 写单个寄存器。返回 0 成功 */
static int MPU_WriteReg(uint8_t reg, uint8_t val)
{
    I2C_Start();
    I2C_SendByte((uint8_t)(MPU_ADDR << 1) | 0u);      /* 器件地址 + 写 */
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }
    I2C_SendByte(reg);
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }
    I2C_SendByte(val);
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }
    I2C_Stop();
    return 0;
}

/* 从 reg 起连读 len 字节（Repeated Start）。返回 0 成功 */
static int MPU_ReadRegs(uint8_t reg, uint8_t len, uint8_t *buf)
{
    uint8_t i;

    I2C_Start();
    I2C_SendByte((uint8_t)(MPU_ADDR << 1) | 0u);      /* 器件地址 + 写 */
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }
    I2C_SendByte(reg);
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    I2C_Start();                                      /* Repeated Start */
    I2C_SendByte((uint8_t)(MPU_ADDR << 1) | 1u);      /* 器件地址 + 读 */
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    for (i = 0u; i < len; i++)
    {
        buf[i] = I2C_ReadByte();
        if (i < (uint8_t)(len - 1u)) { I2C_SendAck(); }
        else                         { I2C_SendNak(); }
    }
    I2C_Stop();
    return 0;
}

/* 初始化 MPU6050。返回 0 成功（必须在任务上下文调用，内部有 vTaskDelay） */
static int MPU_Init(void)
{
    uint8_t id = 0u;

    if (MPU_ReadRegs(MPU_REG_WHO_AM_I, 1u, &id) != 0) { return -1; }
    if (id != 0x68u) { return -1; }                   /* MPU6050 WHO_AM_I 固定 0x68 */

    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x80u);          /* 芯片复位 */
    vTaskDelay(pdMS_TO_TICKS(100u));
    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x01u);          /* 唤醒，时钟=X 轴陀螺 PLL */
    vTaskDelay(pdMS_TO_TICKS(10u));
    MPU_WriteReg(MPU_REG_SMPLRT_DIV, 0x07u);          /* 1kHz/8 = 125Hz 内部采样 */
    MPU_WriteReg(MPU_REG_CONFIG,     0x03u);          /* DLPF 44Hz，滤高频抖动 */
    MPU_WriteReg(MPU_REG_ACCEL_CONFIG, 0x00u);        /* ±2g：1g=16384LSB，与计步宏匹配 */
    return 0;
}

/* 读三轴加速度原始值。返回 0 成功 */
static int MPU_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t raw[6];

    if (MPU_ReadRegs(MPU_REG_ACCEL_XOUT_H, 6u, raw) != 0) { return -1; }

    *ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    *ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    *az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
    return 0;
}

static void Task_PEDO(void *pvParameters)
{
    int16_t     ax, ay, az;
    uint32_t    sum, mag;
    uint32_t    mag_buf[PEDO_MEDIAN_N];   /* 中值滤波滑窗 */
    uint8_t     buf_idx;
    uint8_t     buf_filled;
    uint32_t    mag_filt;                 /* 滤波后的模长 */
    uint32_t    win_max, win_min;         /* 当前检测窗口的模长极值 */
    TickType_t  last_step;
    uint8_t     evt;
    uint8_t     retry;
    uint8_t     i;

    (void)pvParameters;

    MPU_I2C_GPIO_Init();

    /* 上电时序防御：MPU6050 就绪可能慢于 MCU，失败重试 5 次（共约 1s） */
    for (retry = 0u; retry < 5u; retry++)
    {
        I2C_BusRecovery();
        if (MPU_Init() == 0)
        {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(200u));
    }

    if (retry >= 5u)
    {
        g_mpu_ok = 0u;
        Log_Print("[MPU6050] NOT found on PB6/PB7, pedometer disabled\r\n"
                  "          check wiring: SCL->PB6  SDA->PB7  VCC->3.3V\r\n");
        vTaskDelete(NULL);   /* 无传感器时删除自身，其他功能照常 */
    }

    g_mpu_ok   = 1u;
    last_step  = xTaskGetTickCount();
    buf_idx    = 0u;
    buf_filled = 0u;
    win_max    = 0u;
    win_min    = 0xFFFFFFFFu;
    for (i = 0u; i < PEDO_MEDIAN_N; i++) { mag_buf[i] = PEDO_1G_LSB; }
    Log_Print("[MPU6050] OK, shake the board to count steps\r\n");

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(PEDO_SAMPLE_MS));

        if (MPU_ReadAccel(&ax, &ay, &az) != 0)
        {
            continue;        /* 读失败（如总线瞬时被拉住）则跳过本拍 */
        }

        sum = (uint32_t)(ax * ax) + (uint32_t)(ay * ay) + (uint32_t)(az * az);
        mag = Isqrt32(sum);

        /* 第一步：野值剔除。I2C 偶发读错会得到离谱模长，直接丢弃，不参与后续计算 */
        if ((mag < PEDO_MAG_MIN) || (mag > PEDO_MAG_MAX))
        {
            continue;
        }

        /* 第二步：5 点中值滤波。手持微动/单点噪声尖峰在这里被抹平 */
        mag_buf[buf_idx] = mag;
        buf_idx = (uint8_t)((buf_idx + 1u) % PEDO_MEDIAN_N);
        if (buf_filled < PEDO_MEDIAN_N) { buf_filled++; }
        mag_filt = Median5(mag_buf[0], mag_buf[1], mag_buf[2], mag_buf[3], mag_buf[4]);

        /* 实时模长（单位 0.01g），供步数页诊断/强度条显示 —— 比原始值稳定得多 */
        g_acc_x100 = (uint32_t)(mag_filt * 100u / PEDO_1G_LSB);

        /* 第三步：峰峰值检测。
         * 统计一个检测窗口内滤波模长的 max-min：
         *   静止时波动 <0.1g，峰峰值远小于 0.6g 阈值 -> 绝不计步
         *   晃动时模长剧烈起伏，峰峰值迅速超过阈值 -> 记一次晃动
         * 计步后重置窗口并进入冷却，冷却期内不再累计，保证"晃一下只加一步" */
        if (mag_filt > win_max) { win_max = mag_filt; }
        if (mag_filt < win_min) { win_min = mag_filt; }

        if ((buf_filled >= PEDO_MEDIAN_N) &&
            ((win_max - win_min) > PEDO_MOTION_LSB) &&
            ((TickType_t)(xTaskGetTickCount() - last_step) >= pdMS_TO_TICKS(PEDO_COOLDOWN_MS)))
        {
            g_steps++;                       /* 一次晃动 = 一步 */
            last_step = xTaskGetTickCount();
            win_max   = mag_filt;            /* 以当前值为基准重开窗口 */
            win_min   = mag_filt;

            /* 通知屏幕刷新（若正显示步数页） */
            evt = GUI_EVT_STEP;
            xQueueSend(qGuiEvt, &evt, 0u);

            /* 串口同步上报 */
            xSemaphoreTake(mUart, portMAX_DELAY);
            USART1_Puts("[PEDO] steps: ");
            USART1_PrintUint(g_steps);
            USART1_Puts("\r\n");
            xSemaphoreGive(mUart);
        }
    }
}



/*============================================================================*/
/*                        STemWin 屏幕显示（Task_GUI）                         */
/*         screen=0 温湿度 / 1 个人信息 / 2 步数，点击屏幕任意位置依次切换       */
/*============================================================================*/

/* 刷新步数页动态区：大数字 + 活动强度条 + 状态灯 + 加速度 */
/* 科技感分段仪表条：level/max 比例点亮 segs 格 */
static void GUI_DrawBar(int x0, int y0, int x1, int y1,
                        uint32_t level, uint32_t max, GUI_COLOR col)
{
    int      i;
    const int segs = 20;
    int      segw = (x1 - x0) / segs;
    uint32_t lit  = (level * segs) / max;
    if (lit > (uint32_t)segs) { lit = (uint32_t)segs; }

    GUI_SetColor(GUI_DARKGRAY);
    GUI_FillRect(x0, y0, x1, y1);
    for (i = 0; i < segs; i++)
    {
        GUI_SetColor(((uint32_t)i < lit) ? col : GUI_BLACK);
        GUI_FillRect(x0 + i * segw + 1, y0 + 2, x0 + (i + 1) * segw - 1, y1 - 2);
    }
}

/* 步数页动态区：大数字 + 活动强度条 + 状态灯 + 加速度 */
static void GUI_UpdateSteps(void)
{
    uint32_t acc = g_acc_x100;
    uint32_t level;
    int      i;

    /* === 大号步数（暗绿发光底 + 霓虹绿主体） === */
    GUI_SetFont(&GUI_Font32B_1);
    GUI_SetBkColor(GUI_BLACK);
    GUI_ClearRect(24, 80, 216, 132);
    GUI_SetColor(0x006000u);
    GUI_DispDecAt((int)g_steps, 74, 83, 5);     /* 发光偏移 */
    GUI_SetColor(GUI_GREEN);
    GUI_DispDecAt((int)g_steps, 72, 81, 5);     /* 主体 */

    /* === 活动强度条 10 格：|ACC-1g| 越大越亮 === */
    if (acc > 100u) { level = acc - 100u; }
    else            { level = (100u > acc) ? (100u - acc) : 0u; }
    level /= 15u;                                 /* 每 0.15g 一格 */
    if (level > 10u) { level = 10u; }

    GUI_ClearRect(24, 150, 216, 170);
    GUI_SetColor(GUI_DARKGRAY);
    GUI_FillRect(26, 152, 214, 168);
    for (i = 0; i < 10; i++)
    {
        if ((uint32_t)i < level)
        {
            if (i < 6u)       { GUI_SetColor(GUI_GREEN);  }
            else if (i < 9u)  { GUI_SetColor(GUI_YELLOW); }
            else              { GUI_SetColor(GUI_RED);    }
        }
        else
        {
            GUI_SetColor(GUI_BLACK);
        }
        GUI_FillRect(28 + i * 19, 154, 44 + i * 19, 166);
    }

    /* === 状态灯 + 实时加速度 === */
    GUI_SetFont(&GUI_Font16_1);
    GUI_ClearRect(24, 194, 216, 216);
    if (g_mpu_ok != 0u)
    {
        GUI_SetColor(GUI_GREEN);
        GUI_FillCircle(32, 204, 5);
        GUI_DispStringAt("ONLINE", 44, 197);
    }
    else
    {
        GUI_SetColor(GUI_RED);
        GUI_FillCircle(32, 204, 5);
        GUI_DispStringAt("NO SENSOR", 44, 197);
    }
    GUI_SetColor(GUI_CYAN);
    GUI_DispStringAt("ACC", 120, 197);
    GUI_DispDecAt((int)(acc / 100u), 148, 197, 1);
    GUI_DispStringAt(".", 156, 197);
    GUI_DispDecAt((int)((acc % 100u) / 10u), 162, 197, 1);
    GUI_DispDecAt((int)(acc % 10u), 170, 197, 1);
    GUI_DispStringAt("g", 178, 197);
}

/* 画一屏：screen=0 温湿度，screen=1 个人信息，screen=2 步数 */
/* 统一科技感页框：清屏 + 发光标题 + 霓虹双线 + 右上角页面指示点 + 主卡片四角亮角 */
static void GUI_TechFrame(const char *title, GUI_COLOR accent, uint8_t page)
{
    uint8_t i;

    GUI_SetBkColor(GUI_BLACK);
    GUI_Clear();

    /* 顶部横向扫描线装饰 */
    GUI_SetColor(GUI_DARKGRAY);
    GUI_DrawHLine(4, 8, 232);
    GUI_DrawHLine(5, 8, 232);

    /* 标题：暗色偏移做发光 + 主色 */
    GUI_SetFont(&GUI_Font24B_1);
    GUI_SetColor(GUI_DARKGRAY);
    GUI_DispStringAt(title, 17, 15);
    GUI_SetColor(accent);
    GUI_DispStringAt(title, 16, 14);

    /* 霓虹双线 */
    GUI_SetColor(accent);
    GUI_DrawHLine(46, 8, 232);
    GUI_SetColor(GUI_DARKGRAY);
    GUI_DrawHLine(47, 8, 232);

    /* 右上角三个页面指示点：当前页高亮实心，其余空心 */
    for (i = 0u; i < GUI_SCREEN_COUNT; i++)
    {
        if (i == page)
        {
            GUI_SetColor(accent);
            GUI_FillRect(186 + i * 18, 17, 198 + i * 18, 29);
        }
        else
        {
            GUI_SetColor(GUI_DARKGRAY);
            GUI_DrawRect(186 + i * 18, 17, 198 + i * 18, 29);
        }
    }

    /* 主卡片：霓虹外框 + 暗内框 + 四角 L 形亮角 */
    GUI_SetColor(accent);
    GUI_DrawRect(12, 56, 228, 284);
    GUI_SetColor(GUI_DARKGRAY);
    GUI_DrawRect(14, 58, 226, 282);
    GUI_SetColor(accent);
    GUI_DrawHLine(56, 12, 36);   GUI_DrawVLine(12, 56, 78);
    GUI_DrawHLine(56, 204, 228); GUI_DrawVLine(228, 56, 78);
    GUI_DrawHLine(284, 12, 36);  GUI_DrawVLine(12, 262, 284);
    GUI_DrawHLine(284, 204, 228); GUI_DrawVLine(228, 262, 284);

    /* 底部状态栏 */
    GUI_SetFont(&GUI_Font6x8);
    GUI_SetColor(GUI_DARKGRAY);
    GUI_DrawHLine(296, 8, 232);
    GUI_SetColor(GUI_WHITE);
    GUI_DispStringAt("TAP: NEXT PAGE", 12, 302);
    GUI_SetColor(GUI_GRAY);
    GUI_DispStringAt("K2:SOS  115200", 128, 302);
}

/* 画一屏：screen=0 温湿度，screen=1 个人信息，screen=2 步数 */
static void GUI_DrawScreen(uint8_t screen)
{
    DHT11_Data snapshot;
    uint8_t    valid;
    uint8_t    temp_dec;
    uint8_t    hum_dec;
    uint32_t   temp_val;
    uint32_t   hum_val;

    if (screen == 0u)
    {
        GUI_TechFrame("ENV MONITOR", GUI_CYAN, 0u);

        taskENTER_CRITICAL();
        valid = g_data_valid;
        if (valid != 0u) { snapshot = g_latest; }
        taskEXIT_CRITICAL();

        GUI_SetFont(&GUI_Font8x16);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("// TEMPERATURE", 24, 66);

        if (valid == 0u)
        {
            GUI_SetFont(&GUI_Font16_1);
            GUI_SetColor(GUI_YELLOW);
            GUI_DispStringAt("Waiting for sensor ...", 24, 110);
        }
        else
        {
            temp_dec = snapshot.temp_dec & 0x7Fu;   /* bit7 是符号位 */
            temp_val = (uint32_t)snapshot.temp_int * 10u + temp_dec;  /* 0.1C */

            /* 大号温度：暗红发光底 + 霓虹红 */
            GUI_SetFont(&GUI_Font32B_1);
            GUI_SetColor(0x400000u);
            GUI_DispDecAt(snapshot.temp_int, 28, 82, 2);
            GUI_DispStringAt(".", 66, 82);
            GUI_SetColor(GUI_RED);
            GUI_DispDecAt(snapshot.temp_int, 26, 80, 2);
            GUI_DispStringAt(".", 64, 80);
            GUI_DispDecAt(temp_dec, 76, 80, 1);
            GUI_SetFont(&GUI_Font16B_1);
            GUI_DispStringAt("C", 100, 90);

            /* 温度仪表条 0~50C */
            GUI_DrawBar(24, 122, 216, 138, temp_val, 500u, GUI_RED);
        }

        GUI_SetFont(&GUI_Font8x16);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("// HUMIDITY", 24, 152);

        if (valid != 0u)
        {
            hum_dec = snapshot.hum_dec;
            hum_val = (uint32_t)snapshot.hum_int * 10u + hum_dec;     /* 0.1% */

            GUI_SetFont(&GUI_Font32B_1);
            GUI_SetColor(0x004040u);
            GUI_DispDecAt(snapshot.hum_int, 28, 168, 2);
            GUI_DispStringAt(".", 66, 168);
            GUI_SetColor(GUI_CYAN);
            GUI_DispDecAt(snapshot.hum_int, 26, 166, 2);
            GUI_DispStringAt(".", 64, 166);
            GUI_DispDecAt(hum_dec, 76, 166, 1);
            GUI_SetFont(&GUI_Font16B_1);
            GUI_DispStringAt("%", 100, 176);

            /* 湿度仪表条 0~100% */
            GUI_DrawBar(24, 208, 216, 224, hum_val, 1000u, GUI_CYAN);
        }

        /* 在线状态灯 */
        GUI_SetFont(&GUI_Font6x8);
        GUI_SetColor(valid != 0u ? GUI_GREEN : GUI_YELLOW);
        GUI_FillCircle(28, 270, 4);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt(valid != 0u ? "DHT11 ONLINE" : "DHT11 WAITING", 38, 267);
    }
    else if (screen == 1u)
    {
        GUI_TechFrame("MY PROFILE", GUI_MAGENTA, 1u);

        /* 几何头像框：外框 + 圆头 + 肩部弧线 */
        GUI_SetColor(GUI_MAGENTA);
        GUI_DrawRect(28, 70, 96, 138);
        GUI_SetColor(GUI_DARKGRAY);
        GUI_DrawRect(30, 72, 94, 136);
        GUI_SetColor(GUI_MAGENTA);
        GUI_FillCircle(62, 96, 13);               /* 头 */
        GUI_DrawHLine(128, 40, 84);               /* 肩 */
        GUI_DrawHLine(130, 36, 88);
        GUI_DrawHLine(132, 34, 90);
        GUI_DrawVLine(56, 109, 128);
        GUI_DrawVLine(68, 109, 128);

        /* 霓虹信息条 */
        GUI_SetFont(&GUI_Font8x16);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("NAME", 112, 74);
        GUI_SetColor(GUI_MAGENTA);
        GUI_DispStringAt("SUI JINHUI", 112, 94);

        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("CLASS", 112, 122);
        GUI_SetColor(GUI_CYAN);
        GUI_DispStringAt("24 YINGWU 2", 112, 142);

        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("STUDENT ID", 24, 156);
        GUI_SetFont(&GUI_Font20B_1);
        GUI_SetColor(GUI_GREEN);
        GUI_DispStringAt("249051191054", 24, 174);

        /* 底部装饰条 */
        GUI_SetColor(GUI_MAGENTA);
        GUI_DrawHLine(214, 24, 216);
        GUI_SetColor(GUI_DARKGRAY);
        GUI_DrawHLine(215, 24, 216);
        GUI_SetFont(&GUI_Font8x16);
        GUI_SetColor(GUI_YELLOW);
        GUI_DispStringAt("STUDENT INFORMATION SYSTEM", 26, 224);

        GUI_SetFont(&GUI_Font6x8);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("// VERIFIED PROFILE //", 58, 262);
    }
    else
    {
        GUI_TechFrame("STEP COUNTER", GUI_GREEN, 2u);

        /* 栏目标签 */
        GUI_SetFont(&GUI_Font8x16);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("// PEDOMETER", 24, 64);
        GUI_DispStringAt("ACTIVITY", 24, 140);
        GUI_DispStringAt("STATUS", 24, 184);

        /* 数字区两侧装饰线 */
        GUI_SetColor(GUI_DARKGRAY);
        GUI_DrawVLine(24, 96, 130);
        GUI_DrawVLine(216, 96, 130);

        /* 动态区：大数字 / 强度条 / 状态灯 / 加速度 */
        GUI_UpdateSteps();

        GUI_SetFont(&GUI_Font6x8);
        GUI_SetColor(GUI_GRAY);
        GUI_DispStringAt("ONE SHAKE = ONE STEP", 62, 262);
    }
}

static void Task_GUI(void *pvParameters)
{
    uint8_t         evt;
    uint8_t         screen = 0u;       /* 上电显示温湿度页面 */
    GUI_PID_STATE   touch_state;
    uint8_t         last_pressed = 0u; /* 上次触摸状态，用于检测按下/松开沿 */
    uint8_t         touching = 0u;     /* 正在触摸中 */
    int             press_x = 0;       /* 按下时的起点坐标 */
    int             press_y = 0;
    int             cur_x = 0;         /* 按住期间最后有效坐标 */
    int             cur_y = 0;
    int             dx, dy;
    uint8_t         tick = 0u;         /* 步数页周期刷新计数 */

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
                GUI_DrawScreen(screen);
            }
            else if (evt == GUI_EVT_DATA)
            {
                if (screen == 0u) { GUI_DrawScreen(screen); }  /* 只有温湿度页需刷新 */
            }
            else if (evt == GUI_EVT_STEP)
            {
                if (screen == 2u) { GUI_UpdateSteps(); }       /* 只刷数字，不整屏重画 */
            }
        }

        /* 周期喂触摸扫描（emWin 要求 10~20ms 调用一次） */
        GUI_TOUCH_Exec();

        /* 步数页每 200ms 刷新一次实时加速度/在线状态（诊断用） */
        tick++;
        if ((tick >= 20u) && (screen == 2u))
        {
            tick = 0u;
            GUI_UpdateSteps();
        }

        /* 点击（tap）检测：按下只记起点，松开时位移小才算"点"——滑动不切屏 */
        GUI_TOUCH_GetState(&touch_state);
        if (touch_state.Pressed != 0u)
        {
            if (last_pressed == 0u)
            {
                /* 按下沿：只记起点坐标，不动作 */
                touching = 1u;
                press_x  = touch_state.x;
                press_y  = touch_state.y;
            }
            /* 按住期间持续跟踪最后有效坐标（松开那拍的坐标不一定可靠） */
            cur_x = touch_state.x;
            cur_y = touch_state.y;
        }
        else if ((last_pressed != 0u) && (touching != 0u))
        {
            /* 松开沿：位移小于 15px 判定为"点击"（手指没滑动），屏幕任意位置有效 */
            touching = 0u;
            dx = cur_x - press_x;
            dy = cur_y - press_y;
            if (dx < 0) { dx = -dx; }
            if (dy < 0) { dy = -dy; }

            if ((dx <= 15) && (dy <= 15))
            {
                screen = (uint8_t)((screen + 1u) % GUI_SCREEN_COUNT);  /* 三页依次循环 */
                GUI_DrawScreen(screen);
            }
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

    /* 创建七个任务（五个功能 + 屏幕 + 计步） */
    xTaskCreate(Task_LED,    "LED",    STACK_LED,    NULL, PRIO_LED,    NULL);
    xTaskCreate(Task_BEEP,   "BEEP",   STACK_BEEP,   NULL, PRIO_BEEP,   NULL);
    xTaskCreate(Task_KEY,    "KEY",    STACK_KEY,    NULL, PRIO_KEY,    NULL);
    xTaskCreate(Task_UART,   "UART",   STACK_UART,   NULL, PRIO_UART,   NULL);
    xTaskCreate(Task_SENSOR, "SENSOR", STACK_SENSOR, NULL, PRIO_SENSOR, NULL);
    xTaskCreate(Task_GUI,    "GUI",    STACK_GUI,    NULL, PRIO_GUI,    NULL);
    xTaskCreate(Task_PEDO,   "PEDO",   STACK_PEDO,   NULL, PRIO_PEDO,   NULL);

    /* 启动横幅（此时调度器未启动，直接发送即可） */
    USART1_Puts("\r\n========================================\r\n");
    USART1_Puts("  FreeRTOS v9.0.0  5-Functions + STemWin LCD\r\n");
    USART1_Puts("  UART: USART1 115200-8-N-1 (PA9/PA10)\r\n");
    USART1_Puts("  LED : PB5/PB0/PB1   BEEP: PA8\r\n");
    USART1_Puts("  K1: cycle pages  TOUCH: tap anywhere  K2: SOS\r\n");
    USART1_Puts("  LCD : ILI9341 240x320    DHT11: PE6\r\n");
    USART1_Puts("  MPU6050 step counter: PB6/PB7 (SW-I2C)\r\n");
    USART1_Puts("  send 'h' for help\r\n");
    USART1_Puts("========================================\r\n");

    vTaskStartScheduler();

    /* 只有内存不足时才会走到这里 */
    for (;;)
    {
    }
}
