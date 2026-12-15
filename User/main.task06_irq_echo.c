/*
 * Task06  USART1 RXNE 中断回显综合例程（功能与参考图一致）
 *  1) USART1 115200-8-N-1，开 RXNE 中断：收到一个字符立刻回显一个字符
 *  2) printf 重定向到 USART1，上电打印 3 行提示
 *  3) KEY1(PA0->EXTI0) 切换彩灯显示开关；KEY2(PC13->EXTI13) 切换蜂鸣器
 *  4) 8 色彩灯循环（红绿蓝黄紫青白+灭），每色 500ms，作为背景任务
 * 工程约束：未编译 stm32f10x_it.c / stm32f10x_exti.c，
 *           故中断服务函数写在 main.c，EXTI 用寄存器配置。
 */
#include "stm32f10x.h"
#include <stdio.h>
#include "bsp_rgb.h"
#include "bsp_beep.h"
#include "bsp_delay.h"

/* ---------- 按键事件标志（中断里置位，主循环里处理） ---------- */
static volatile uint8_t s_key1_pressed = 0;
static volatile uint8_t s_key2_pressed = 0;

/* ---------- printf 重定向到 USART1 ---------- */
int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
    return ch;
}

/* ---------- USART1 内核级中断开关：NVIC 使能 USART1_IRQn ---------- */
static void USART1_NVIC_Config(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* ---------- 配置 USART1: 115200 8-N-1，收发全双工，使能接收中断 ----------
 * 配置链路：
 *  ① 开时钟（GPIOA + USART1，同属 APB2）
 *  ② TX=PA9 复用推挽输出；RX=PA10 浮空输入（接收 CH340 电平）
 *  ③ USART_Init() 设波特率/字长/停止位/校验位/收发模式
 *  ④ USART_ITConfig(RXNE, ENABLE) 打开“外设级接收中断开关”
 *  ⑤ USART1_NVIC_Config() 打开“内核级中断开关”
 *  ⑥ USART_Cmd() 最后使能串口外设本身
 */
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    /* ① 开时钟：GPIOA + USART1 同属 APB2，一条语句即可，无需 AFIO */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* ② TX = PA9：复用推挽输出，引脚交给 USART1 外设控制 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* ③ RX = PA10：浮空输入，接收 CH340 送来的电平 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* ④ USART 参数：115200 / 8 数据位 / 1 停止位 / 无校验 / 无流控 / 收发 */
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    /* ⑤ 外设级中断开关：收到一个字节（RXNE 置位）就发中断请求 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    /* ⑥ 内核级中断开关：NVIC 使能 USART1_IRQn */
    USART1_NVIC_Config();

    /* ⑦ 最后使能串口外设本身 */
    USART_Cmd(USART1, ENABLE);
}

/* ---------- USART1 中断服务函数：收一个字符立刻回显一个字符 ---------- */
void USART1_IRQHandler(void)
{
    uint8_t ch;

    /* 判断 RXNE 中断是否发生 */
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);   /* 读 DR 自动清 RXNE */

        /* 原样发回，实现 echo（Type a char, MCU echoes it back） */
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
        {
        }
        USART_SendData(USART1, (uint16_t)ch);
    }
}

/* ---------- 按键 EXTI 配置：K1=PA0->EXTI0，K2=PC13->EXTI13，上升沿 ----------
 * 按键按下接 3V3 为高电平，故上升沿触发；EXTI 用寄存器配（工程未编 exti.c）
 */
static void EXTI_Key_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 开 GPIOA、GPIOC、AFIO 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    /* K1 = PA0 浮空输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* K2 = PC13 浮空输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* 把 PA0->EXTI0，PC13->EXTI13 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

    /* 使能 line0、line13 中断，上升沿触发，禁下降沿，清挂起 */
    EXTI->IMR  |=  (1u << 0) | (1u << 13);
    EXTI->RTSR |=  (1u << 0) | (1u << 13);
    EXTI->FTSR &= ~((1u << 0) | (1u << 13));
    EXTI->PR    =  (1u << 0) | (1u << 13);

    /* NVIC：EXTI0 与 EXTI15_10 两个向量 */
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;

    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_Init(&NVIC_InitStructure);
}

/* K1(PA0->EXTI0) 中断服务函数：置位按键标志 */
void EXTI0_IRQHandler(void)
{
    if (EXTI->PR & (1u << 0))
    {
        EXTI->PR = (1u << 0);        /* 清挂起 */
        s_key1_pressed = 1;         /* 置位标志，主循环里翻彩灯开关 */
    }
}

/* K2(PC13->EXTI13，与 EXTI10~15 共用向量) 中断服务函数 */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI->PR & (1u << 13))
    {
        EXTI->PR = (1u << 13);       /* 清挂起 */
        s_key2_pressed = 1;         /* 置位标志，主循环里翻蜂鸣器 */
    }
}

/* ---------- 8 色彩循环表：沿用背景任务，函数指针逐个点亮 ---------- */
typedef void (*ColorFunc)(void);

static void LED_RED(void)     { RGB_SetColor(255, 0, 0); }
static void LED_GREEN(void)   { RGB_SetColor(0, 255, 0); }
static void LED_BLUE(void)    { RGB_SetColor(0, 0, 255); }
static void LED_YELLOW(void)  { RGB_SetColor(255, 255, 0); }
static void LED_PURPLE(void)  { RGB_SetColor(128, 0, 255); }
static void LED_CYAN(void)    { RGB_SetColor(0, 255, 255); }
static void LED_WHITE(void)   { RGB_SetColor(255, 255, 255); }
static void LED_ALL_OFF(void) { RGB_SetColor(0, 0, 0); }

static const ColorFunc color_cycle[] =
{
    LED_RED, LED_GREEN, LED_BLUE, LED_YELLOW,
    LED_PURPLE, LED_CYAN, LED_WHITE, LED_ALL_OFF
};
#define COLOR_COUNT   ((uint8_t)(sizeof(color_cycle) / sizeof(color_cycle[0])))

#define DELAY_SLICES  5        /* 把 500ms 拆成 5 段 100ms */
#define DELAY_SHORT   100      /* 每片 ~100ms */

/* ---------- 主程序 ---------- */
int main(void)
{
    uint8_t i, slice;
    uint8_t led_show = 1;      /* LED 彩灯显示开关 */
    uint8_t beep_on = 0;       /* 蜂鸣器开关 */

    /* 中断优先级分组：2 位抢占 + 2 位子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    RGB_Init();                /* RGB 彩灯初始化 */
    BEEP_Init();               /* 蜂鸣器初始化 */
    USART1_Config();           /* 串口中断：本任务新增 */
    EXTI_Key_Config();         /* 按键中断：任务 5 保留，作对照 */

    /* printf 已重定向到 USART1：开机提示（波特率 115200 8-N-1） */
    printf("\r\n==== Task06 USART1 RXNE interrupt echo ====\r\n");
    printf("Baud 115200 8-N-1. Type a char, MCU echoes it back.\r\n");
    printf("KEY1 toggles LED, KEY2 toggles BEEP (task5 kept).\r\n");

    while (1)
    {
        /* 按键事件：中断置位标志，这里消抖后执行翻转 */
        if (s_key1_pressed)
        {
            Delay_ms(20);                       /* 软件消抖 */
            s_key1_pressed = 0;
            led_show = !led_show;               /* KEY1 切换彩灯显示开关 */
        }

        if (s_key2_pressed)
        {
            Delay_ms(20);                       /* 软件消抖 */
            s_key2_pressed = 0;
            beep_on = !beep_on;                 /* KEY2 切换蜂鸣器 */
            if (beep_on)
            {
                BEEP_On();
            }
            else
            {
                BEEP_Off();
            }
        }

        /* 背景任务：8 色彩循环，每色 500ms（5 × 100ms） */
        for (i = 0; i < COLOR_COUNT; i++)
        {
            if (led_show)
            {
                color_cycle[i]();
            }
            else
            {
                LED_ALL_OFF();
            }

            for (slice = 0; slice < DELAY_SLICES; slice++)
            {
                Delay_ms(DELAY_SHORT);          /* ~100ms */
            }
        }
    }
}
