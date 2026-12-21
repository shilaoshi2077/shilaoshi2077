#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

/* ============================================================
 * MPU6050 六轴 IMU 驱动（野火指南者，软件模拟 I2C）
 * 引脚：SCL = PB6，SDA = PB7（板载 I2C1 位置），无 INT，轮询采样。
 * 计步：加速度合成幅值越界检测 + 回稳判定 + 冷却计数，
 *       保证"晃一下只增加一步"，持续乱晃不会连加。
 * ============================================================ */

/* 软件 I2C 引脚（用户确认：PB6=SCL, PB7=SDA） */
#define MPU_I2C_CLK        (RCC_APB2Periph_GPIOB)
#define MPU_SCL_PORT       GPIOB
#define MPU_SCL_PIN        GPIO_Pin_6
#define MPU_SDA_PORT       GPIOB
#define MPU_SDA_PIN        GPIO_Pin_7

/* MPU6050 设备地址（AD0 接地 = 0x68） */
#define MPU6050_ADDR       0x68u
#define MPU6050_W          0xD0u   /* (0x68 << 1) | 0 */
#define MPU6050_R          0xD1u   /* (0x68 << 1) | 1 */

/* 常用寄存器 */
#define MPU_REG_SMPLRT_DIV 0x19u
#define MPU_REG_CONFIG     0x1Au
#define MPU_REG_GYRO_CFG   0x1Bu
#define MPU_REG_ACCEL_CFG  0x1Cu
#define MPU_REG_INT_ENABLE 0x38u
#define MPU_REG_PWR_MGMT_1 0x6Bu
#define MPU_REG_WHO_AM_I   0x75u
#define MPU_REG_ACCEL_XH   0x3Bu   /* AXH..AZL 共 6 字节连续 */

/* 计步灵敏度档位（加速度合成幅值 |a| 相对 1g 的偏差阈值，单位 g） */
#define STEP_SENS_LOW      0.25f   /* 灵敏 */
#define STEP_SENS_MID      0.40f   /* 中等（默认） */
#define STEP_SENS_HIGH     0.60f   /* 迟钝 */

/* 冷却采样次数：任务每 20ms 调一次 StepTick，20 次 = 400ms */
#define STEP_COOLDOWN_TICKS 20u

typedef struct
{
    int16_t ax, ay, az;      /* 原始加速度（±2g 时 16384 LSB/g） */
} MPU_Accel;

/* API */
uint8_t MPU6050_Init(void);                       /* 返回 1=检测到 MPU6050 且初始化成功 */
uint8_t MPU6050_WhoAmI(void);                     /* 读器件 ID，正常返回 0x68 */
void    MPU6050_ReadAccel(MPU_Accel *a);          /* 读三轴加速度原始值 */
float   MPU6050_AccelG(const MPU_Accel *a);       /* 合成幅值，单位 g（静止约 1.0） */

void    MPU6050_StepConfig(float sens_g);         /* 设置计步灵敏度（偏差阈值） */
uint8_t MPU6050_StepTick(void);                   /* 每 20ms 调用一次，返回 1=新增一步 */

#endif /* __MPU6050_H */
