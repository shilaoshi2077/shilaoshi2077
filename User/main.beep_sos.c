/**
 * 蜂鸣器 SOS 求救信号（野火「指南者」STM32F103VET6）
 *
 * 硬件：蜂鸣器接 PA8，经 S8050(NPN) + S8550(PNP) 两级驱动（原理图第 3 页）
 *       PA8 输出高电平 -> 蜂鸣器响；输出低电平 -> 静音
 *
 * 时序：标准摩尔斯电码，1 个时间单位 = 200ms
 *       S = · · ·      O = — — —      S = · · ·
 *       点 = 1 单位，划 = 3 单位，符号间隔 = 1 单位，
 *       字母间隔 = 3 单位，每轮 SOS 之间 = 7 单位
 *
 * 用法：把本文件内容替换到 User\main.c 即可编译（本文件未加入 Keil 工程组，
 *       不会与 main.c 的 main 函数冲突）。
 */
#include "stm32f10x.h"

#define BEEP_PORT        GPIOA
#define BEEP_PIN         GPIO_Pin_8
#define BEEP_CLK         RCC_APB2Periph_GPIOA

#define MORSE_UNIT_MS    200U

#define BEEP_ON()        GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()       GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/* SysTick 轮询延时：不启用中断，不与 SysTick_Handler 冲突 */
static void delay_ms(uint32_t ms)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms-- > 0U)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }
    SysTick->CTRL = 0U;
}

static void beep_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(BEEP_CLK, ENABLE);

    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    BEEP_OFF();                 /* 上电先静音 */
}

/* 点：响 1 单位 */
static void morse_dot(void)
{
    BEEP_ON();
    delay_ms(MORSE_UNIT_MS);
    BEEP_OFF();
}

/* 划：响 3 单位 */
static void morse_dash(void)
{
    BEEP_ON();
    delay_ms(3U * MORSE_UNIT_MS);
    BEEP_OFF();
}

/* 静音若干单位 */
static void morse_gap(uint8_t units)
{
    delay_ms((uint32_t)units * MORSE_UNIT_MS);
}

/* S = · · · */
static void morse_S(void)
{
    morse_dot();  morse_gap(1);
    morse_dot();  morse_gap(1);
    morse_dot();
}

/* O = — — — */
static void morse_O(void)
{
    morse_dash(); morse_gap(1);
    morse_dash(); morse_gap(1);
    morse_dash();
}

int main(void)
{
    beep_init();

    while (1)
    {
        morse_S();  morse_gap(3);   /* S 与 O 之间 */
        morse_O();  morse_gap(3);   /* O 与 S 之间 */
        morse_S();  morse_gap(7);   /* 一轮结束后停顿，再重复 */
    }
}
