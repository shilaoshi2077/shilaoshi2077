#include "bsp_beep.h"

/*
 * 硬件（野火「指南者」原理图第 3 页）：
 * 蜂鸣器由 PA8 经 S8050(NPN) + S8550(PNP) 两级驱动
 * PA8 高电平 -> 响；低电平 -> 静音
 */
#define BEEP_PORT     GPIOA
#define BEEP_PIN      GPIO_Pin_8
#define BEEP_CLK      RCC_APB2Periph_GPIOA

void BEEP_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(BEEP_CLK, ENABLE);

    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    BEEP_Off();                 /* 上电先静音 */
}

void BEEP_On(void)
{
    GPIO_SetBits(BEEP_PORT, BEEP_PIN);
}

void BEEP_Off(void)
{
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}
