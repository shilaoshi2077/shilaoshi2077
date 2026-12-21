#ifndef __XPT2046_H
#define __XPT2046_H

#include "stm32f10x.h"

/* ============================================================
 * XPT2046 电阻触摸屏驱动（野火指南者，软件模拟 SPI）
 * 引脚（与 LCD FSMC / DHT11 / RGB / KEY 均不冲突）：
 *   PENIRQ = PE4 (低电平有效)   CS = PD13
 *   CLK    = PE0                MOSI = PE2      MISO = PE3
 * 校准参数存 STM32 内部 Flash 最后一页，掉电不丢失。
 * ============================================================ */

/* 触摸中断引脚 */
#define XPT2046_PENIRQ_GPIO_CLK    RCC_APB2Periph_GPIOE
#define XPT2046_PENIRQ_GPIO_PORT   GPIOE
#define XPT2046_PENIRQ_GPIO_PIN    GPIO_Pin_4
#define XPT2046_PENIRQ_ActiveLevel 0
#define XPT2046_PENIRQ_Read()      GPIO_ReadInputDataBit(XPT2046_PENIRQ_GPIO_PORT, XPT2046_PENIRQ_GPIO_PIN)

/* 软件 SPI 引脚 */
#define XPT2046_SPI_GPIO_CLK       (RCC_APB2Periph_GPIOE | RCC_APB2Periph_GPIOD)
#define XPT2046_SPI_CS_PIN         GPIO_Pin_13
#define XPT2046_SPI_CS_PORT        GPIOD
#define XPT2046_SPI_CLK_PIN        GPIO_Pin_0
#define XPT2046_SPI_CLK_PORT       GPIOE
#define XPT2046_SPI_MOSI_PIN       GPIO_Pin_2
#define XPT2046_SPI_MOSI_PORT      GPIOE
#define XPT2046_SPI_MISO_PIN       GPIO_Pin_3
#define XPT2046_SPI_MISO_PORT      GPIOE

#define XPT2046_CS_ENABLE()        GPIO_ResetBits(XPT2046_SPI_CS_PORT, XPT2046_SPI_CS_PIN)
#define XPT2046_CS_DISABLE()       GPIO_SetBits(XPT2046_SPI_CS_PORT, XPT2046_SPI_CS_PIN)
#define XPT2046_CLK_HIGH()         GPIO_SetBits(XPT2046_SPI_CLK_PORT, XPT2046_SPI_CLK_PIN)
#define XPT2046_CLK_LOW()          GPIO_ResetBits(XPT2046_SPI_CLK_PORT, XPT2046_SPI_CLK_PIN)
#define XPT2046_MOSI_1()           GPIO_SetBits(XPT2046_SPI_MOSI_PORT, XPT2046_SPI_MOSI_PIN)
#define XPT2046_MOSI_0()           GPIO_ResetBits(XPT2046_SPI_MOSI_PORT, XPT2046_SPI_MOSI_PIN)
#define XPT2046_MISO()             GPIO_ReadInputDataBit(XPT2046_SPI_MISO_PORT, XPT2046_SPI_MISO_PIN)

/* XPT2046 通道选择控制字 */
#define XPT2046_CHANNEL_X          0x90u   /* 读 X 方向 AD */
#define XPT2046_CHANNEL_Y          0xD0u   /* 读 Y 方向 AD */

/* 内部 Flash 存储校准参数（F103ZE 512KB，最后一页 2KB） */
#define XPT_FLASH_FLAG_ADDR        0x0807F800u
#define XPT_FLASH_PARA_ADDR        0x0807F804u
#define XPT_FLASH_FLAG             0xA5A5A5A5u

/* 触摸状态 */
#define TOUCH_PRESSED              1u
#define TOUCH_NOT_PRESSED          0u

typedef struct
{
    int16_t x;
    int16_t y;
} XPT_Point;

/* 6 参数校准系数：disp_x = ax*adx + ay*ady + cx ; disp_y = bx*adx + by*ady + cy */
typedef struct
{
    float ax, ay, cx;
    float bx, by, cy;
} XPT_Para;

/* API */
void     XPT2046_Init(void);
uint8_t  XPT2046_TouchDetect(void);                       /* 状态机消抖检测：按下返回 1 */
uint8_t  XPT2046_ReadRaw(int16_t *adx, int16_t *ady);     /* 中值滤波读原始 AD，成功返回 1 */
uint8_t  XPT2046_GetPoint(uint16_t *x, uint16_t *y);      /* 读校准后屏幕坐标，成功返回 1 */

uint8_t  XPT2046_LoadPara(void);                           /* 从内部 Flash 读参数，1=有效 */
uint8_t  XPT2046_IsCalibrated(void);                       /* 查询是否已有有效校准参数 */
uint8_t  XPT2046_RunCalibration(void (*drawCross)(uint16_t, uint16_t));
                                                           /* 交互校准：4 点，回调画十字 */
void     XPT2046_PrintPara(void);                          /* 串口打印当前校准系数 */

#endif /* __XPT2046_H */
