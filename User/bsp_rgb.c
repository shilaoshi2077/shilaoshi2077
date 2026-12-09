#include "bsp_rgb.h"

/* 亮度(0~255) -> 比较寄存器：共阳极低电平有效，所以取反 */
static uint16_t RGB_BrightToCcr(uint8_t brightness)
{
    return (uint16_t)(RGB_PWM_PERIOD -
           (uint16_t)((uint32_t)brightness * RGB_PWM_PERIOD / 255u));
}

void RGB_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB2PeriphClockCmd(RGB_GPIO_CLK | RGB_AFIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(RGB_TIM_CLK, ENABLE);

    /* TIM3 部分重映射：CH1->PB4, CH2->PB5, CH3->PB0, CH4->PB1 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    /* 先配置定时器输出为“灭”，再接上引脚，避免上电瞬间乱闪 */
    TIM_TimeBaseStructure.TIM_Period = RGB_PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = RGB_PWM_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(RGB_TIM, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = RGB_PWM_PERIOD; /* 占空比 100% 高电平 -> 熄灭 */
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC2Init(RGB_TIM, &TIM_OCInitStructure);     /* PB5 红 */
    TIM_OC3Init(RGB_TIM, &TIM_OCInitStructure);     /* PB0 绿 */
    TIM_OC4Init(RGB_TIM, &TIM_OCInitStructure);     /* PB1 蓝 */

    TIM_OC2PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(RGB_TIM, ENABLE);

    GPIO_InitStructure.GPIO_Pin = RGB_PIN_MASK;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);

    TIM_Cmd(RGB_TIM, ENABLE);
    RGB_SetColor(0, 0, 0);
}

/*
 * 设置 RGB 颜色，每个通道 0~255
 * 例：RGB_SetColor(255, 0, 0) 为纯红
 */
void RGB_SetColor(uint8_t red, uint8_t green, uint8_t blue)
{
    TIM_SetCompare2(RGB_TIM, RGB_BrightToCcr(red));   /* PB5 */
    TIM_SetCompare3(RGB_TIM, RGB_BrightToCcr(green)); /* PB0 */
    TIM_SetCompare4(RGB_TIM, RGB_BrightToCcr(blue));  /* PB1 */
}
