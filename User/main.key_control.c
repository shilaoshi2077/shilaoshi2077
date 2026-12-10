/**
 * 按键控制板载 RGB 灯与蜂鸣器（野火「指南者」STM32F103VET6）
 *
 * 原理图连接：
 *   K1 / KEY1 -> PA0，按下接 3V3（高电平有效），板载 4.7K 下拉 + 104 电容消抖
 *   K2 / KEY2 -> PC13，按下接 3V3（高电平有效），板载 4.7K 下拉 + 104 电容消抖
 *   RGB 灯共阳极：PB5(红) / PB0(绿) / PB1(蓝)，低电平点亮
 *   蜂鸣器：PA8 经三极管驱动，高电平响、低电平静音
 *
 * 功能：K1 按一下灯亮、再按一下灯灭；K2 按一下蜂鸣器响、再按一下静音。
 */
#include "stm32f10x.h"
#include "bsp_rgb.h"
#include "bsp_beep.h"
#include "bsp_delay.h"

#define KEY1_PORT        GPIOA
#define KEY1_PIN         GPIO_Pin_0
#define KEY1_CLK         RCC_APB2Periph_GPIOA
#define KEY2_PORT        GPIOC
#define KEY2_PIN         GPIO_Pin_13
#define KEY2_CLK         RCC_APB2Periph_GPIOC

#define KEY_DEBOUNCE_MS  20U

static void KEY_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK, ENABLE);

    /* 板载已有 4.7K 下拉电阻，按键按下为高电平，配置为浮空输入 */
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);

    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);
}

/* 返回 1 表示检测到一次新的按下（低->高的上升沿），state 保存该键的当前稳定电平 */
static uint8_t KEY_Pressed(GPIO_TypeDef* port, uint16_t pin, uint8_t *state)
{
    uint8_t level;

    if (GPIO_ReadInputDataBit(port, pin) == Bit_SET)
        level = 1u;
    else
        level = 0u;

    if (level == *state)
        return 0u;

    Delay_ms(KEY_DEBOUNCE_MS);   /* 软件消抖 */

    if (GPIO_ReadInputDataBit(port, pin) == Bit_SET)
        level = 1u;
    else
        level = 0u;

    if (level == *state)
        return 0u;               /* 只是抖动，忽略 */

    *state = level;
    return (level == 1u) ? 1u : 0u;   /* 只在按下时触发，松开不触发 */
}

int main(void)
{
    uint8_t key1_state = 0u;
    uint8_t key2_state = 0u;
    uint8_t led_on = 0u;
    uint8_t beep_on = 0u;

    KEY_Init();
    RGB_Init();
    BEEP_Init();

    while (1)
    {
        if (KEY_Pressed(KEY1_PORT, KEY1_PIN, &key1_state))
        {
            led_on = (uint8_t)!led_on;

            /* 共阳极低电平点亮：全亮为白光；若只要红灯，改成 RGB_SetColor(255, 0, 0) */
            if (led_on)
                RGB_SetColor(255u, 255u, 255u);
            else
                RGB_SetColor(0u, 0u, 0u);
        }

        if (KEY_Pressed(KEY2_PORT, KEY2_PIN, &key2_state))
        {
            beep_on = (uint8_t)!beep_on;

            if (beep_on)
                BEEP_On();
            else
                BEEP_Off();
        }
    }
}
