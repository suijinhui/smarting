/**
  ******************************************************************************
  * @file    mpu6050_pedometer.c
  * @brief   MPU6050 DMP 计步（手环步数）—— STM32F103 标准库单文件版
  *
  * 功能：
  *   1) 软件模拟 I2C（PB6=SCL / PB7=SDA，AD0 接地即地址 0x68）
  *   2) SysTick 1ms 时基，为 DMP 库提供毫秒计数与延时
  *   3) 移植 InvenSense MotionDriver v5.1.3：加载 DMP 固件、使能计步器
  *   4) 每秒通过 USART1(PA9/PA10, 115200) 上报 DMP 输出的步数
  *
  * 硬件依据：《野火_指南者原理图_2020-05-06》
  *   MPU6050 模块：SCL->PB6, SDA->PB7, AD0 悬空/接地(0x68), INT->PA11(本例不用)
  *   USART1 -> CH340G (PA9=TX / PA10=RX)
  *
  * 说明：DMP 计步由 MPU6050 内部 DMP 完成，MCU 只需周期性读步数寄存器；
  *       计步阈值可用 dmp_set_pedometer_* 系列函数微调（见库头文件）。
  ******************************************************************************
  */

#include "stm32f10x.h"

/* InvenSense MotionDriver 头文件（库在 Libraries/MPU6050_DMP） */
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"

/*-------------------- 软件 I2C 引脚（改引脚只需改这几个宏）--------------------*/
#define MPU_I2C_CLK             RCC_APB2Periph_GPIOB
#define MPU_I2C_PORT            GPIOB
#define MPU_I2C_SCL_PIN         GPIO_Pin_6
#define MPU_I2C_SDA_PIN         GPIO_Pin_7

/* 开漏输出 + 上拉（模块已带 4.7k 上拉；开漏可避免总线冲突） */
#define SCL_HIGH()              GPIO_SetBits(MPU_I2C_PORT,   MPU_I2C_SCL_PIN)
#define SCL_LOW()               GPIO_ResetBits(MPU_I2C_PORT, MPU_I2C_SCL_PIN)
#define SDA_HIGH()              GPIO_SetBits(MPU_I2C_PORT,   MPU_I2C_SDA_PIN)
#define SDA_LOW()               GPIO_ResetBits(MPU_I2C_PORT, MPU_I2C_SDA_PIN)
#define SDA_READ()              GPIO_ReadInputDataBit(MPU_I2C_PORT, MPU_I2C_SDA_PIN)

/*-------------------- 应用配置 --------------------*/
#define USART1_BAUDRATE         115200u
#define DMP_FIFO_RATE_HZ        50u     /* DMP 输出速率 50Hz */
#define PRINT_INTERVAL_MS       1000u   /* 每秒打印一次步数 */

/*-------------------- 毫秒时基 --------------------*/
static volatile uint32_t s_sys_ms = 0u;

void SysTick_Handler(void)
{
    s_sys_ms++;
}

/*============================================================================*/
/*                        精确微秒延时（DWT @72MHz）                           */
/*============================================================================*/
#define DWT_CONTROL             (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT              (*(volatile uint32_t *)0xE0001004u)
#define DEMCR                   (*(volatile uint32_t *)0xE000EDFCu)
#define DEMCR_TRCENA            (1UL << 24)
#define DWT_CYCCNTENA           (1UL << 0)

static void Delay_Us(uint32_t us)
{
    uint32_t start  = DWT_CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000u);
    while ((uint32_t)(DWT_CYCCNT - start) < cycles)
    {
    }
}

/*============================================================================*/
/*                    软件 I2C 底层时序                                        */
/*============================================================================*/

static void MPU_I2C_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(MPU_I2C_CLK | RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Pin   = MPU_I2C_SCL_PIN | MPU_I2C_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;     /* 开漏，配合外部上拉 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_I2C_PORT, &gpio);

    SCL_HIGH();
    SDA_HIGH();
}

static void I2C_Start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    Delay_Us(5u);
    SDA_LOW();                  /* SCL 高时 SDA 下降沿 = 起始 */
    Delay_Us(5u);
    SCL_LOW();
}

static void I2C_Stop(void)
{
    SCL_LOW();
    SDA_LOW();
    Delay_Us(5u);
    SCL_HIGH();
    Delay_Us(5u);
    SDA_HIGH();                 /* SCL 高时 SDA 上升沿 = 停止 */
}

/* 等待应答：返回 0=有 ACK，1=无 ACK */
static uint8_t I2C_WaitAck(void)
{
    uint8_t ack;

    SDA_HIGH();                 /* 释放 SDA，交给从机 */
    Delay_Us(5u);
    SCL_HIGH();
    Delay_Us(5u);
    ack = (uint8_t)SDA_READ();
    SCL_LOW();
    Delay_Us(5u);
    return ack;
}

static void I2C_Ack(void)
{
    SDA_LOW();
    Delay_Us(2u);
    SCL_HIGH();
    Delay_Us(5u);
    SCL_LOW();
    Delay_Us(2u);
    SDA_HIGH();
}

static void I2C_NoAck(void)
{
    SDA_HIGH();
    Delay_Us(2u);
    SCL_HIGH();
    Delay_Us(5u);
    SCL_LOW();
}

static void I2C_SendByte(uint8_t byte)
{
    uint8_t i;

    for (i = 0u; i < 8u; i++)
    {
        if ((byte & 0x80u) != 0u) { SDA_HIGH(); }
        else                      { SDA_LOW();  }
        byte <<= 1;
        Delay_Us(2u);
        SCL_HIGH();
        Delay_Us(5u);
        SCL_LOW();
        Delay_Us(2u);
    }
}

static uint8_t I2C_ReadByte(void)
{
    uint8_t i;
    uint8_t byte = 0u;

    SDA_HIGH();                 /* 切换为输入（开漏释放） */
    for (i = 0u; i < 8u; i++)
    {
        byte <<= 1;
        SCL_HIGH();
        Delay_Us(5u);
        if (SDA_READ() != Bit_RESET) { byte |= 0x01u; }
        SCL_LOW();
        Delay_Us(5u);
    }
    return byte;
}

/*============================================================================*/
/*             MotionDriver 平台函数（供 inv_mpu.c 等库回调）                  */
/*============================================================================*/

/* 写从机寄存器：addr=7位地址，reg=起始寄存器，len=字节数 */
int MPU_I2C_Write(uint8_t slave_addr, uint8_t reg_addr, uint8_t length, const uint8_t *data)
{
    uint8_t i;

    I2C_Start();
    I2C_SendByte((uint8_t)(slave_addr << 1));       /* 写方向 */
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    I2C_SendByte(reg_addr);
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    for (i = 0u; i < length; i++)
    {
        I2C_SendByte(data[i]);
        if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }
    }
    I2C_Stop();
    return 0;
}

/* 读从机寄存器：先写寄存器地址，再重复起始读数据 */
int MPU_I2C_Read(uint8_t slave_addr, uint8_t reg_addr, uint8_t length, uint8_t *data)
{
    uint8_t i;

    I2C_Start();
    I2C_SendByte((uint8_t)(slave_addr << 1));       /* 写方向：送寄存器地址 */
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    I2C_SendByte(reg_addr);
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    I2C_Start();                                    /* 重复起始 */
    I2C_SendByte((uint8_t)((slave_addr << 1) | 0x01u)); /* 读方向 */
    if (I2C_WaitAck() != 0u) { I2C_Stop(); return -1; }

    for (i = 0u; i < length; i++)
    {
        data[i] = I2C_ReadByte();
        if (i == (uint8_t)(length - 1u)) { I2C_NoAck(); }
        else                             { I2C_Ack();   }
    }
    I2C_Stop();
    return 0;
}

void MPU_Delay_ms(uint32_t ms)
{
    uint32_t start = s_sys_ms;
    while ((uint32_t)(s_sys_ms - start) < ms)
    {
    }
}

void MPU_Get_ms(unsigned long *count)
{
    *count = (unsigned long)s_sys_ms;
}

/*============================================================================*/
/*                            USART1 输出                                      */
/*============================================================================*/

static void USART1_Config(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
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

static void USART1_Putc(char ch)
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
        USART1_Putc(*str++);
    }
}

static void USART1_PrintUint(unsigned long val)
{
    char buf[16];
    uint8_t i = 0u;
    uint8_t j;

    if (val == 0u)
    {
        USART1_Putc('0');
        return;
    }
    while (val > 0u)
    {
        buf[i++] = (char)('0' + (val % 10u));
        val /= 10u;
    }
    for (j = i; j > 0u; j--)
    {
        USART1_Putc(buf[j - 1u]);
    }
}

/*============================================================================*/
/*                              DMP 初始化                                     */
/*============================================================================*/

static uint8_t DMP_Init(void)
{
    if (mpu_init() != 0)                        /* 初始化 MPU6050 */
    {
        USART1_Puts("[DMP] mpu_init FAILED\r\n");
        return 1u;
    }
    USART1_Puts("[DMP] mpu_init OK\r\n");

    /* 使能加速度+陀螺仪传感器 */
    if (mpu_set_sensors(INV_XYZ_GYRO | INV_XYZ_ACCEL) != 0)
    {
        USART1_Puts("[DMP] mpu_set_sensors FAILED\r\n");
        return 1u;
    }

    /* 配置 FIFO 输出加速度+陀螺仪 */
    if (mpu_configure_fifo(INV_XYZ_GYRO | INV_XYZ_ACCEL) != 0)
    {
        USART1_Puts("[DMP] mpu_configure_fifo FAILED\r\n");
        return 1u;
    }

    if (mpu_set_sample_rate(DMP_FIFO_RATE_HZ) != 0)
    {
        USART1_Puts("[DMP] mpu_set_sample_rate FAILED\r\n");
        return 1u;
    }

    /* 加载 DMP 固件（约 1 秒，写入芯片内部 RAM） */
    USART1_Puts("[DMP] Loading firmware ...\r\n");
    MPU_Delay_ms(500u);
    if (dmp_load_motion_driver_firmware() != 0)
    {
        USART1_Puts("[DMP] load firmware FAILED\r\n");
        return 1u;
    }
    USART1_Puts("[DMP] Firmware loaded\r\n");

    if (dmp_set_fifo_rate(DMP_FIFO_RATE_HZ) != 0)
    {
        USART1_Puts("[DMP] dmp_set_fifo_rate FAILED\r\n");
        return 1u;
    }

    /* 使能计步特性（Pedometer 在 DMP 中始终使能，这里显式声明） */
    if (dmp_enable_feature(DMP_FEATURE_PEDOMETER) != 0)
    {
        USART1_Puts("[DMP] dmp_enable_feature FAILED\r\n");
        return 1u;
    }

    /* 启动 DMP */
    if (mpu_set_dmp_state(1) != 0)
    {
        USART1_Puts("[DMP] mpu_set_dmp_state FAILED\r\n");
        return 1u;
    }
    USART1_Puts("[DMP] DMP running\r\n");

    return 0u;
}

/*============================================================================*/
/*                                  main                                       */
/*============================================================================*/

int main(void)
{
    unsigned long steps = 0u;
    uint32_t      last_print = 0u;

    /* 72MHz 系统时钟（SystemInit 在启动文件中已调用） */
    DEMCR |= DEMCR_TRCENA;
    DWT_CYCCNT = 0u;
    DWT_CONTROL |= DWT_CYCCNTENA;

    /* SysTick 1ms 中断：为 DMP 库提供毫秒时基 */
    SysTick_Config(SystemCoreClock / 1000u);

    USART1_Config();
    MPU_I2C_Init();

    USART1_Puts("\r\n=== MPU6050 DMP Pedometer (STM32F103) ===\r\n");
    USART1_Puts("I2C: PB6=SCL PB7=SDA  UART: 115200\r\n");

    if (DMP_Init() != 0u)
    {
        USART1_Puts("[DMP] Init failed, stop.\r\n");
        while (1)
        {
        }
    }

    USART1_Puts("Walking to generate steps ...\r\n");

    for (;;)
    {
        /* 通过 DMP 读取步数（DMP 硬件自动计步，MCU 只读结果） */
        if (dmp_get_pedometer_step_count(&steps) == 0)
        {
            if ((uint32_t)(s_sys_ms - last_print) >= PRINT_INTERVAL_MS)
            {
                last_print = s_sys_ms;
                USART1_Puts("STEPS: ");
                USART1_PrintUint(steps);
                USART1_Puts("\r\n");
            }
        }
    }
}
