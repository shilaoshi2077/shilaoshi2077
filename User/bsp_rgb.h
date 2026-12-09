#ifndef __BSP_RGB_H
#define __BSP_RGB_H

#include "stm32f10x.h"

/*
 * 野火「指南者」开发板（STM32F103VET6）板载 RGB 灯
 *
 * 原理图连接：共阳极接 3V3，低电平点亮、高电平熄灭
 *   R -> PB5  -> TIM3_CH2（TIM3 部分重映射）
 *   G -> PB0  -> TIM3_CH3
 *   B -> PB1  -> TIM3_CH4
 *
 * 因此 PWM 占空比需要取反：亮度 255 对应 CCR=0（常低），亮度 0 对应 CCR=ARR（常高）。
 */

#define RGB_PORT              GPIOB
#define RGB_R_PIN             GPIO_Pin_5
#define RGB_G_PIN             GPIO_Pin_0
#define RGB_B_PIN             GPIO_Pin_1
#define RGB_PIN_MASK          (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define RGB_TIM               TIM3
#define RGB_TIM_CLK           RCC_APB1Periph_TIM3
#define RGB_GPIO_CLK          RCC_APB2Periph_GPIOB
#define RGB_AFIO_CLK          RCC_APB2Periph_AFIO

/* 72MHz / (71+1) / (999+1) = 1kHz PWM，肉眼无闪烁 */
#define RGB_PWM_PRESCALER     71
#define RGB_PWM_PERIOD        1000

void RGB_Init(void);
void RGB_SetColor(uint8_t red, uint8_t green, uint8_t blue);

#endif /* __BSP_RGB_H */
