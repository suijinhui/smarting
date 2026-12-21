/*-----------------------------------------------------------------------------
 * 文件: stm32_mpu6050.h
 * 说明: InvenSense MotionDriver v5.1.3 在 STM32F103(标准库) 上的移植适配层
 *       把库需要的平台函数映射到应用层提供的软件 I2C / SysTick 毫秒计数。
 *       应用层 (mpu6050_pedometer.c) 需提供:
 *         int  MPU_I2C_Write(uint8_t addr, uint8_t reg, uint8_t len, const uint8_t *data);
 *         int  MPU_I2C_Read (uint8_t addr, uint8_t reg, uint8_t len, uint8_t *data);
 *         void MPU_Delay_ms(uint32_t ms);
 *         void MPU_Get_ms(uint32_t *cnt);
 *-----------------------------------------------------------------------------*/
#ifndef __STM32_MPU6050_H
#define __STM32_MPU6050_H

#include <stdint.h>
#include <math.h>
#include <stdlib.h>

/* 选用 MPU6050，屏蔽其它器件 */
#define MPU6050
#undef  MPU6500
#undef  MPU9150
#undef  MPU9250
#undef  MOTION_DRIVER_TARGET_MSP430
#undef  EMPL_TARGET_MSP430
#undef  EMPL_TARGET_UC3L0

/* 器件 I2C 地址 (AD0 接地 = 0x68；库内部用 7 位地址) */
#define MPU6050_ADDR            0x68u

/* 平台函数映射 */
#define i2c_write(addr, reg, len, data)   MPU_I2C_Write((addr), (reg), (len), (data))
#define i2c_read(addr, reg, len, data)    MPU_I2C_Read ((addr), (reg), (len), (data))
#define delay_ms(ms)                      MPU_Delay_ms((ms))
#define get_ms(cnt)                       MPU_Get_ms((cnt))

/* 库用到的辅助宏/函数 */
#ifndef min
#define min(a, b)   (((a) < (b)) ? (a) : (b))
#endif

/* reg_int_cb 本应用不使用中断回调，定义成空操作避免链接错误 */
#define reg_int_cb(cb, port, pin)   do { (void)(cb); (void)(port); (void)(pin); } while (0)

/* 库里 MSP430 遗留的 __NOP() -> ARMCC 的 __nop() */
#define __NOP()   __nop()

/* labs / fabsf 由 <stdlib.h> / <math.h> 提供 */

/* 应用层提供的平台函数声明（get_ms 用 unsigned long*，匹配库内调用） */
int  MPU_I2C_Write(uint8_t slave_addr, uint8_t reg_addr, uint8_t length, const uint8_t *data);
int  MPU_I2C_Read (uint8_t slave_addr, uint8_t reg_addr, uint8_t length, uint8_t *data);
void MPU_Delay_ms (uint32_t ms);
void MPU_Get_ms   (unsigned long *count);

#endif /* __STM32_MPU6050_H */
