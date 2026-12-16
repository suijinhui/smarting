/**
  ******************************************************************************
  * @file    dht11_uart.c
  * @brief   DHT11 单总线驱动 + USART1 温湿度输出（STM32F103 标准库，单文件版）
  *
  * 文件内容：
  *   1) DHT11 单总线驱动：GPIO 动态输入/输出切换、发送起始信号、等待应答、
  *      逐位读取 5 字节、校验和校验、成功/失败返回值
  *   2) USART1(PA9=TX / PA10=RX, 115200-8-N-1) 初始化与字符串/数值输出
  *   3) SysTick 1ms 时基 + DWT 周期计数精确 us 延时，每 2 秒采样并打印
  *
  * 硬件依据：
  *   《野火_指南者原理图_2020-05-06》
  *       DHT11/DS18B20 接口 U16：DATA -> PE6；USART1 -> CH340G(PA9/PA10)
  *       => 数据线在 GPIOE，必须先使能 RCC_APB2Periph_GPIOE 时钟
  *   《DHT11 说明书_奥松电子》表 7（单总线时序）：
  *       Tbe 主机起始低电平 18~30ms（典型 20ms）
  *       Tgo 主机释放总线 10~35us（典型 13us）
  *       Trel 应答低电平 78~88us（典型 83us）
  *       Treh 应答高电平 80~92us（典型 87us）
  *       TLOW 数据位低电平 50~58us（典型 54us）
  *       TH0 数据"0"高电平 23~27us；TH1 数据"1"高电平 68~74us
  *       一次 40bit，高位先传：湿度整数/小数、温度整数、温度符号+小数、校验
  *       校验字节 = 湿度高 + 湿度低 + 温度高 + 温度低
  *       采样间隔 >= 2s（TS 最小 2s），上电后等待 >= 2s 再读
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "stm32f10x_it.h"   /* g_sys_ms：SysTick 1ms 计数，见 stm32f10x_it.c */

/*-------------------- DHT11 引脚映射（改引脚只需改这三个宏）--------------------*/
#define DHT11_GPIO_CLK          RCC_APB2Periph_GPIOE
#define DHT11_GPIO_PORT         GPIOE
#define DHT11_GPIO_PIN          GPIO_Pin_6

/*-------------------- Cortex-M3 DWT 精确 us 延时 --------------------*/
#define DWT_CONTROL             (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT              (*(volatile uint32_t *)0xE0001004u)
#define DEMCR                   (*(volatile uint32_t *)0xE000EDFCu)
#define DEMCR_TRCENA            (1UL << 24)
#define DWT_CYCCNTENA           (1UL << 0)

/*-------------------- 应用配置 --------------------*/
#define USART1_BAUDRATE         115200u
#define SAMPLE_INTERVAL_MS      2000u
#define DHT11_POWER_ON_DELAY_MS 2000u

/*-------------------- 读取状态返回值 --------------------*/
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

/* 静态函数前置声明 */
static void  DWT_DelayInit(void);
static void  Delay_Us(uint32_t us);
static void  Delay_Ms(uint32_t ms);
static void  DHT11_Init(void);
static void  DHT11_LineLow(void);
static void  DHT11_LineRelease(void);
static uint8_t DHT11_LineRead(void);
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us);
static uint8_t DHT11_ReadByte(void);
static DHT11_Status DHT11_Read(DHT11_Data *data);
static void  USART1_Config(void);
static void  USART1_PutChar(char ch);
static void  USART1_Puts(const char *str);
static void  USART1_PrintUint(uint16_t val);
static void  PrintReading(const DHT11_Data *data, DHT11_Status status);

/*============================================================================*/
/*                          精确延时（DWT + SysTick）                          */
/*============================================================================*/

static void DWT_DelayInit(void)
{
    DEMCR |= DEMCR_TRCENA;      /* 使能 ITM/DWT 跟踪块 */
    DWT_CYCCNT = 0u;
    DWT_CONTROL |= DWT_CYCCNTENA;  /* 启动周期计数器 */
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

/* 毫秒级延时基于 SysTick 的 g_sys_ms（由 SysTick_Handler 每 1ms 自增） */
static void Delay_Ms(uint32_t ms)
{
    uint32_t start = g_sys_ms;
    while ((uint32_t)(g_sys_ms - start) < ms)
    {
    }
}

/*============================================================================*/
/*                          DHT11 单总线驱动                                  */
/*============================================================================*/

/**
  * @brief  DHT11 初始化：使能 GPIOE 时钟，总线置空闲高电平
  * @note   数据线在 PE6，必须先开 GPIOE 时钟，否则 GPIO_Init 无效
  */
static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);
    DHT11_LineRelease();        /* 空闲时由上拉保持高电平 */
}

/* 主机拉低总线：切换为开漏输出并输出低电平 */
static void DHT11_LineLow(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = DHT11_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;   /* 开漏：低电平主动拉低，高电平靠上拉 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &gpio);
    GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN);
}

/* 释放总线：切换为上拉输入，空闲保持高电平并读取传感器输出 */
static void DHT11_LineRelease(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = DHT11_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;      /* 上拉输入：释放总线并准备接收 */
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
    return 1u;                  /* 成功等到目标电平 */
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
  * @brief  读取一次 DHT11 温湿度
  * @param  data : 输出数据指针
  * @retval DHT11_OK / DHT11_ERR_NO_ACK / DHT11_ERR_CHECKSUM
  */
static DHT11_Status DHT11_Read(DHT11_Data *data)
{
    uint8_t raw[5] = {0u};
    uint8_t i;

    if (data == (DHT11_Data *)0)
    {
        return DHT11_ERR_NO_ACK;
    }

    /* 1. 起始信号：主机拉低 20ms（规格 18~30ms）后释放 */
    DHT11_LineLow();
    Delay_Us(20000u);
    DHT11_LineRelease();
    Delay_Us(30u);              /* Tgo：主机释放总线 10~35us */

    /* 2. 等待应答：低 83us -> 高 87us -> 第 1 位数据低电平 */
    if (DHT11_WaitLevel(0u, 100u) == 0u) { return DHT11_ERR_NO_ACK; }
    if (DHT11_WaitLevel(1u, 120u) == 0u) { return DHT11_ERR_NO_ACK; }
    if (DHT11_WaitLevel(0u, 150u) == 0u) { return DHT11_ERR_NO_ACK; }

    /* 3. 逐位读取 5 字节（40bit） */
    for (i = 0u; i < 5u; i++)
    {
        raw[i] = DHT11_ReadByte();
    }

    /* 4. 校验和校验：低 8 位相等才有效 */
    if ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    /* 5. 校验通过，输出结果 */
    data->hum_int  = raw[0];
    data->hum_dec  = raw[1];
    data->temp_int = raw[2];
    data->temp_dec = raw[3];
    data->checksum = raw[4];
    return DHT11_OK;
}

/*============================================================================*/
/*                        USART1 输出与格式化                                 */
/*============================================================================*/

static void USART1_Config(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    /* USART1 -> PA9(TX) / PA10(RX)，经 CH340G 转 USB 串口 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = USART1_BAUDRATE;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_Cmd(USART1, ENABLE);
}

static void USART1_PutChar(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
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
    char buf[6];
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

static void PrintReading(const DHT11_Data *data, DHT11_Status status)
{
    uint8_t neg;
    uint8_t decimal;

    if (status != DHT11_OK)
    {
        if (status == DHT11_ERR_NO_ACK)
        {
            USART1_Puts("DHT11 Error: No Response / Timeout\r\n");
        }
        else
        {
            USART1_Puts("DHT11 Error: Checksum Fail\r\n");
        }
        return;
    }

    neg     = (data->temp_dec & 0x80u) ? 1u : 0u;   /* bit7 为温度符号位 */
    decimal = data->temp_dec & 0x7Fu;

    USART1_Puts("Temp: ");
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

/*============================================================================*/
/*                                  主程序                                    */
/*============================================================================*/

int main(void)
{
    DHT11_Data data;
    DHT11_Status status;
    uint32_t last_ms;

    /* SysTick 1ms 时基：72MHz / 1000 = 72000 */
    SysTick_Config(SystemCoreClock / 1000u);

    DWT_DelayInit();                    /* 使能 DWT 精确 us 延时 */
    DHT11_Init();                       /* 使能 GPIOE 时钟 + 总线空闲高 */
    USART1_Config();

    USART1_Puts("\r\n=== DHT11 Temperature & Humidity (STM32F103) ===\r\n");
    USART1_Puts("DHT11 DATA = PE6, UART = USART1 115200-8-N-1\r\n");

    Delay_Ms(DHT11_POWER_ON_DELAY_MS);  /* DHT11 上电初始化至少 2s */

    last_ms = g_sys_ms;
    while (1)
    {
        if ((uint32_t)(g_sys_ms - last_ms) >= SAMPLE_INTERVAL_MS)
        {
            last_ms += SAMPLE_INTERVAL_MS;
            status = DHT11_Read(&data);
            PrintReading(&data, status);
        }
    }
}
