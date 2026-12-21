/* ============================================================
 * MPU6050 六轴 IMU 驱动 —— 野火指南者，软件模拟 I2C (PB6/PB7)
 * 用于智能手环计步：加速度幅值越界 + 回稳 + 冷却状态机
 * ============================================================ */
#include "mpu6050.h"
#include <math.h>

/* ---------- 软件 I2C 延时（72MHz，空循环约几十 ns/次） ---------- */
static void mpu_delay(void)
{
    volatile uint16_t i;
    for (i = 0u; i < 30u; i++) { }
}

/* ---------- SDA 方向切换 ---------- */
static void MPU_SDA_OUT(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = MPU_SDA_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_SDA_PORT, &g);
}
static void MPU_SDA_IN(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = MPU_SDA_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_SDA_PORT, &g);
}

#define MPU_SCL_H()  GPIO_SetBits(MPU_SCL_PORT, MPU_SCL_PIN)
#define MPU_SCL_L()  GPIO_ResetBits(MPU_SCL_PORT, MPU_SCL_PIN)
#define MPU_SDA_H()  GPIO_SetBits(MPU_SDA_PORT, MPU_SDA_PIN)
#define MPU_SDA_L()  GPIO_ResetBits(MPU_SDA_PORT, MPU_SDA_PIN)
#define MPU_SDA_RD() GPIO_ReadInputDataBit(MPU_SDA_PORT, MPU_SDA_PIN)

/* ---------- I2C 起始 / 停止 ---------- */
static void MPU_I2C_Start(void)
{
    MPU_SDA_OUT();
    MPU_SCL_H();
    MPU_SDA_H();  mpu_delay();
    MPU_SDA_L();  mpu_delay();   /* SCL 高时 SDA 下降沿 = START */
    MPU_SCL_L();  mpu_delay();
}
static void MPU_I2C_Stop(void)
{
    MPU_SDA_OUT();
    MPU_SCL_L();
    MPU_SDA_L();  mpu_delay();
    MPU_SCL_H();  mpu_delay();
    MPU_SDA_H();  mpu_delay();   /* SCL 高时 SDA 上升沿 = STOP */
}

/* ---------- 等待应答：返回 0=有 ACK，1=无 ACK ---------- */
static uint8_t MPU_I2C_WaitAck(void)
{
    uint8_t t = 0u;
    MPU_SDA_IN();
    MPU_SDA_H();
    mpu_delay();
    MPU_SCL_H();
    mpu_delay();
    while (MPU_SDA_RD())
    {
        if (++t > 250u) { MPU_I2C_Stop(); return 1u; }
    }
    MPU_SCL_L();
    return 0u;
}
static void MPU_I2C_Ack(void)
{
    MPU_SDA_OUT();
    MPU_SCL_L(); MPU_SDA_L(); mpu_delay();
    MPU_SCL_H(); mpu_delay();
    MPU_SCL_L();
}
static void MPU_I2C_NoAck(void)
{
    MPU_SDA_OUT();
    MPU_SCL_L(); MPU_SDA_H(); mpu_delay();
    MPU_SCL_H(); mpu_delay();
    MPU_SCL_L();
}

/* ---------- 写一个字节 ---------- */
static void MPU_I2C_WriteByte(uint8_t dat)
{
    uint8_t i;
    MPU_SDA_OUT();
    for (i = 0u; i < 8u; i++)
    {
        MPU_SCL_L(); mpu_delay();
        if (dat & 0x80u) MPU_SDA_H(); else MPU_SDA_L();
        dat <<= 1;
        mpu_delay();
        MPU_SCL_H(); mpu_delay();
    }
    MPU_SCL_L();
}
/* ---------- 读一个字节 ---------- */
static uint8_t MPU_I2C_ReadByte(void)
{
    uint8_t i, dat = 0u;
    MPU_SDA_IN();
    for (i = 0u; i < 8u; i++)
    {
        MPU_SCL_L(); mpu_delay();
        MPU_SCL_H(); mpu_delay();
        dat <<= 1;
        if (MPU_SDA_RD()) dat |= 0x01u;
    }
    MPU_SCL_L();
    return dat;
}

/* ---------- 写寄存器 ---------- */
static void MPU_WriteReg(uint8_t reg, uint8_t val)
{
    MPU_I2C_Start();
    MPU_I2C_WriteByte(MPU6050_W);
    MPU_I2C_WaitAck();
    MPU_I2C_WriteByte(reg);
    MPU_I2C_WaitAck();
    MPU_I2C_WriteByte(val);
    MPU_I2C_WaitAck();
    MPU_I2C_Stop();
}

/* ---------- 读寄存器（单字节） ---------- */
static uint8_t MPU_ReadReg(uint8_t reg)
{
    uint8_t val;
    MPU_I2C_Start();
    MPU_I2C_WriteByte(MPU6050_W);
    MPU_I2C_WaitAck();
    MPU_I2C_WriteByte(reg);
    MPU_I2C_WaitAck();
    MPU_I2C_Start();                       /* 重复起始 */
    MPU_I2C_WriteByte(MPU6050_R);
    MPU_I2C_WaitAck();
    val = MPU_I2C_ReadByte();
    MPU_I2C_NoAck();
    MPU_I2C_Stop();
    return val;
}

/* ---------- 连续读多个字节 ---------- */
static void MPU_ReadBytes(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    MPU_I2C_Start();
    MPU_I2C_WriteByte(MPU6050_W);
    MPU_I2C_WaitAck();
    MPU_I2C_WriteByte(reg);
    MPU_I2C_WaitAck();
    MPU_I2C_Start();
    MPU_I2C_WriteByte(MPU6050_R);
    MPU_I2C_WaitAck();
    for (i = 0u; i < len; i++)
    {
        buf[i] = MPU_I2C_ReadByte();
        if (i < (uint8_t)(len - 1u)) MPU_I2C_Ack();
        else                         MPU_I2C_NoAck();
    }
    MPU_I2C_Stop();
}

/* ================= 对外 API ================= */

uint8_t MPU6050_WhoAmI(void)
{
    return MPU_ReadReg(MPU_REG_WHO_AM_I);
}

uint8_t MPU6050_Init(void)
{
    GPIO_InitTypeDef g;
    uint8_t id;

    RCC_APB2PeriphClockCmd(MPU_I2C_CLK, ENABLE);

    /* SCL 推挽输出 */
    g.GPIO_Pin = MPU_SCL_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_SCL_PORT, &g);
    /* SDA 初始推挽输出（后续动态切换） */
    MPU_SDA_OUT();
    MPU_SCL_H();
    MPU_SDA_H();

    /* 上电稳定 */
    {
        volatile uint32_t d;
        for (d = 0u; d < 20000u; d++) { }
    }

    id = MPU6050_WhoAmI();
    if (id != MPU6050_ADDR) return 0u;      /* 未检测到器件 */

    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x80u); /* 复位 */
    {
        volatile uint32_t d;
        for (d = 0u; d < 20000u; d++) { }
    }
    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x00u); /* 唤醒，内部 8MHz 时钟 */
    MPU_WriteReg(MPU_REG_SMPLRT_DIV, 0x07u); /* 采样率 1kHz/(1+7)=125Hz */
    MPU_WriteReg(MPU_REG_CONFIG,     0x06u); /* DLPF 5Hz，抑抖 */
    MPU_WriteReg(MPU_REG_GYRO_CFG,   0x00u); /* 陀螺 ±250dps（本例不用） */
    MPU_WriteReg(MPU_REG_ACCEL_CFG,  0x00u); /* 加速度 ±2g，16384 LSB/g */
    MPU_WriteReg(MPU_REG_INT_ENABLE, 0x00u); /* 关中断，纯轮询 */

    MPU6050_StepConfig(STEP_SENS_MID);       /* 默认中等灵敏度 */
    return 1u;
}

void MPU6050_ReadAccel(MPU_Accel *a)
{
    uint8_t buf[6];
    MPU_ReadBytes(MPU_REG_ACCEL_XH, buf, 6u);
    a->ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    a->ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    a->az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
}

float MPU6050_AccelG(const MPU_Accel *a)
{
    float x = (float)a->ax / 16384.0f;
    float y = (float)a->ay / 16384.0f;
    float z = (float)a->az / 16384.0f;
    return sqrtf(x * x + y * y + z * z);    /* 静止时约 1.0g */
}

/* ---------- 计步状态机 ----------
 * ARMED  : 已就绪，检测到幅值偏差超阈值 → 计一步并进入 COOLDOWN
 * COOLDOWN: 冷却期内不计数；待幅值回稳(偏差 < 阈值的一半)且冷却结束 → 回 ARMED
 * 效果：一次连续晃动只计一步，必须停稳后再次晃动才计下一步。
 */
static float     s_sens   = STEP_SENS_MID;
static uint8_t   s_cooldown = 0u;
static uint8_t   s_armed  = 1u;

void MPU6050_StepConfig(float sens_g)
{
    s_sens = sens_g;
}

uint8_t MPU6050_StepTick(void)
{
    MPU_Accel a;
    float dev;
    uint8_t step = 0u;

    MPU6050_ReadAccel(&a);
    dev = MPU6050_AccelG(&a) - 1.0f;
    if (dev < 0.0f) dev = -dev;

    if (s_armed)
    {
        if (dev > s_sens)
        {
            step = 1u;             /* 越界 → 计一步 */
            s_armed = 0u;          /* 立即锁定，防止同一次晃动连加 */
            s_cooldown = STEP_COOLDOWN_TICKS;
        }
    }
    else
    {
        if (s_cooldown > 0u) s_cooldown--;
        /* 冷却结束 且 已回稳（偏差低于阈值一半）才重新就绪 */
        if ((s_cooldown == 0u) && (dev < (s_sens * 0.5f)))
        {
            s_armed = 1u;
        }
    }
    return step;
}
