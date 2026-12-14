/**
 * 按键中断控制板载 RGB 灯与蜂鸣器（野火「指南者」STM32F103VET6）
 *
 * 原理图连接：
 *   K1 / KEY1 -> PA0  -> EXTI Line0 ，按下接 3V3（高电平），上升沿触发中断
 *   K2 / KEY2 -> PC13 -> EXTI Line13，按下接 3V3（高电平），上升沿触发中断
 *   RGB 灯共阳极：PB5(红) / PB0(绿) / PB1(蓝)，低电平点亮
 *   蜂鸣器：PA8 经三极管驱动，高电平响、低电平静音
 *
 * 中断机制说明：
 *   1) GPIO 浮空输入（板载 4.7K 下拉 + 104 电容已做硬件消抖）
 *   2) EXTI 线与 PA0 / PC13 绑定，上升沿触发（按下的瞬间）
 *   3) ISR 只置事件标志，真正的动作放到主循环执行（中断里不延时、不阻塞）
 *   4) 本工程未把 stm32f10x_it.c 加入编译，也未编译 stm32f10x_exti.c，
 *      所以 ISR 直接写在 main.c，EXTI 寄存器直接配置，无需改动工程结构
 *
 * 功能：K1 按一下灯亮、再按一下灯灭；K2 按一下蜂鸣器响、再按一下静音。
 */
#include "stm32f10x.h"
#include "bsp_rgb.h"
#include "bsp_beep.h"
#include "bsp_delay.h"

/* ---------- 硬件连接定义 ---------- */
#define KEY1_PORT         GPIOA
#define KEY1_PIN          GPIO_Pin_0
#define KEY1_CLK          RCC_APB2Periph_GPIOA
#define KEY1_EXTI_LINE    EXTI_Line0
#define KEY1_IRQ_CHANNEL  EXTI0_IRQn

#define KEY2_PORT         GPIOC
#define KEY2_PIN          GPIO_Pin_13
#define KEY2_CLK          RCC_APB2Periph_GPIOC
#define KEY2_EXTI_LINE    EXTI_Line13
#define KEY2_IRQ_CHANNEL  EXTI15_10_IRQn

#define KEY_ON            Bit_SET
#define KEY_DEBOUNCE_MS   20U

/* 中断事件标志：ISR 置 1，主循环清零并处理（volatile 防止被优化掉） */
static volatile uint8_t s_key1_event = 0u;
static volatile uint8_t s_key2_event = 0u;

/* ---------- 按键 GPIO + EXTI + NVIC 初始化 ---------- */
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef gpio;
    NVIC_InitTypeDef nvic;

    /* PA0 / PC13 / AFIO 时钟：AFIO 用于把 GPIO 引脚映射到 EXTI 线 */
    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK | RCC_APB2Periph_AFIO, ENABLE);

    /* 浮空输入：板载 4.7K 下拉，未按下为低，按下接 3V3 变高 */
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);

    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* EXTI0 <- PA0，EXTI13 <- PC13（该函数在 stm32f10x_gpio.c 中实现） */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

    /* EXTI 寄存器：上升沿触发 + 使能中断
       工程未编译 stm32f10x_exti.c，故直接写寄存器（等效 EXTI_Init） */
    EXTI->IMR  |=  (KEY1_EXTI_LINE | KEY2_EXTI_LINE);   /* 使能中断线 */
    EXTI->RTSR |=  (KEY1_EXTI_LINE | KEY2_EXTI_LINE);   /* 上升沿触发：按下瞬间 */
    EXTI->FTSR &= ~(KEY1_EXTI_LINE | KEY2_EXTI_LINE);   /* 不用下降沿 */

    EXTI->PR = (KEY1_EXTI_LINE | KEY2_EXTI_LINE);       /* 清上电残留挂起位 */

    /* NVIC：使能 EXTI0 和 EXTI15_10 两个中断向量 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    nvic.NVIC_IRQChannel                   = KEY1_IRQ_CHANNEL;
    nvic.NVIC_IRQChannelPreemptionPriority = 0x01;
    nvic.NVIC_IRQChannelSubPriority        = 0x01;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel                   = KEY2_IRQ_CHANNEL;
    NVIC_Init(&nvic);                       /* 其余参数沿用，优先级相同 */
}

/* ---------- 中断服务函数：只置标志，不做耗时操作 ---------- */

/* K1：PA0 -> EXTI Line0 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & KEY1_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY1_EXTI_LINE;   /* 写 1 清除挂起标志 */
        s_key1_event = 1u;
    }
}

/* K2：PC13 -> EXTI Line13，与 EXTI10~15 共用中断向量 */
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & KEY2_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY2_EXTI_LINE;
        s_key2_event = 1u;
    }
}

/* ---------- 主程序 ---------- */
int main(void)
{
    uint8_t led_on  = 0u;
    uint8_t beep_on = 0u;

    KEY_EXTI_Init();
    RGB_Init();
    BEEP_Init();

    while (1)
    {
        /* K1：切换 RGB 灯亮灭 */
        if (s_key1_event)
        {
            s_key1_event = 0u;
            Delay_ms(KEY_DEBOUNCE_MS);   /* 中断触发后软件消抖 */

            if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == KEY_ON)
            {
                led_on = (uint8_t)!led_on;

                /* 共阳极低电平点亮：全亮为白光；只亮红灯可改成 RGB_SetColor(255,0,0) */
                RGB_SetColor(led_on ? 255u : 0u,
                             led_on ? 255u : 0u,
                             led_on ? 255u : 0u);
            }

            /* 丢弃消抖窗口内因抖动新置的标志，避免一次按键翻转多次 */
            EXTI->PR = KEY1_EXTI_LINE;
            s_key1_event = 0u;
        }

        /* K2：切换蜂鸣器响 / 停 */
        if (s_key2_event)
        {
            s_key2_event = 0u;
            Delay_ms(KEY_DEBOUNCE_MS);

            if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == KEY_ON)
            {
                beep_on = (uint8_t)!beep_on;

                if (beep_on)
                    BEEP_On();
                else
                    BEEP_Off();
            }

            EXTI->PR = KEY2_EXTI_LINE;
            s_key2_event = 0u;
        }
    }
}
