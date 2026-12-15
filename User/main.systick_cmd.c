/*
 * SysTick 精准时基 + 上位机串口命令控制
 * ------------------------------------------------------------------
 * 1) SysTick 配成 1ms 中断时基（72MHz/1000 = 72000 次翻转 = 1ms），
 *    七色灯用“毫秒时间戳比较”切换，每色精准 500ms。
 *    ★ 全程不调用 Delay_ms()：它是轮询方式且会重配 SysTick，
 *      用了就会破坏这里的 1ms 中断时基。
 * 2) USART1 115200-8-N-1，RXNE 中断接收上位机命令，单字符回显确认。
 * 3) 命令表（串口助手发送单个字符）：
 *      '0' -> 灯亮（白光常亮）
 *      '1' -> 灯灭
 *      '2' -> 亮起七色灯（红绿蓝黄紫青白循环，每色精准 500ms）
 *      '3' -> 蜂鸣器响
 *      '4' -> 蜂鸣器不响
 * 工程约束：未编译 stm32f10x_it.c / stm32f10x_exti.c，
 *           中断服务函数全部写在 main.c。
 */
#include "stm32f10x.h"
#include <stdio.h>
#include "bsp_rgb.h"
#include "bsp_beep.h"

/* ---------- SysTick 1ms 时基（中断里只做自增，不在中断里延时） ---------- */
static volatile uint32_t s_ms_tick = 0;      /* 系统运行毫秒数，每 1ms 加 1 */

void SysTick_Handler(void)
{
    s_ms_tick++;                             /* 唯一工作：毫秒计数 */
}

/* ---------- 串口接收命令（中断置标志，主循环处理） ---------- */
static volatile uint8_t s_rx_ch = 0;         /* 收到的命令字符 */
static volatile uint8_t s_rx_flag = 0;       /* 1 = 收到新命令 */

/* ---------- printf 重定向到 USART1 ---------- */
int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
    return ch;
}

/* ---------- USART1 NVIC 配置 ---------- */
static void USART1_NVIC_Config(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* ---------- USART1: PA9=TX / PA10=RX，115200-8-N-1，开 RXNE 中断 ---------- */
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* TX = PA9 复用推挽 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* RX = PA10 浮空输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);   /* 外设级：收到字节发中断 */
    USART1_NVIC_Config();                            /* 内核级：使能 USART1_IRQn */
    USART_Cmd(USART1, ENABLE);
}

/* USART1 中断服务函数：存命令 + 置标志 + 单字符回显 */
void USART1_IRQHandler(void)
{
    uint8_t ch;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);     /* 读 DR 自动清 RXNE */
        s_rx_ch = ch;                                /* 保存命令字符 */
        s_rx_flag = 1;                               /* 通知主循环处理 */

        /* 单字符回显：上位机发什么就看到什么，确认命令已送达 */
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
        {
        }
        USART_SendData(USART1, (uint16_t)ch);
    }
}

/* ---------- 七色表：红 绿 蓝 黄 紫 青 白 ---------- */
static const uint8_t color_table[7][3] =
{
    {255,   0,   0},   /* 红 */
    {  0, 255,   0},   /* 绿 */
    {  0,   0, 255},   /* 蓝 */
    {255, 255,   0},   /* 黄 */
    {255,   0, 255},   /* 紫 */
    {  0, 255, 255},   /* 青 */
    {255, 255, 255}    /* 白 */
};
#define COLOR_COUNT    7U
#define COLOR_PERIOD   500U                 /* 每色精准 500ms */

/* ---------- 主程序 ---------- */
int main(void)
{
    uint8_t  led_mode = 0;                   /* LED 模式：0=灭 1=常亮 2=七色循环 */
    uint8_t  color_idx = 0;                  /* 当前颜色索引 0~6 */
    uint32_t cycle_last = 0;                 /* 上次切色的时间戳(ms) */

    /* 中断优先级分组：2 位抢占 + 2 位子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    RGB_Init();                              /* RGB 彩灯（PB5/PB0/PB1） */
    BEEP_Init();                             /* 蜂鸣器（PA8） */
    USART1_Config();                         /* 串口命令接收 */

    /* SysTick = 1ms 中断时基：SystemCoreClock(72MHz)/1000 */
    SysTick_Config(SystemCoreClock / 1000U);

    /* 上电提示：告诉上位机有哪些命令 */
    printf("\r\n==== SysTick 7-color + UART command ====\r\n");
    printf("0:LED on  1:LED off  2:7color(500ms)  3:BEEP on  4:BEEP off\r\n");

    while (1)
    {
        /* ---- 1) 处理上位机命令（中断只置标志，这里执行） ---- */
        if (s_rx_flag)
        {
            s_rx_flag = 0;                   /* 先清标志，避免重复处理 */

            switch (s_rx_ch)
            {
                case '0':                    /* 输入 0：灯亮（白光常亮） */
                    led_mode = 1;
                    RGB_SetColor(255, 255, 255);
                    break;

                case '1':                    /* 输入 1：灯灭 */
                    led_mode = 0;
                    RGB_SetColor(0, 0, 0);
                    break;

                case '2':                    /* 输入 2：亮起七色灯，每色精准 500ms */
                    led_mode = 2;
                    color_idx = 0;
                    cycle_last = s_ms_tick;  /* 从第 0 色开始重新计时 */
                    RGB_SetColor(color_table[0][0], color_table[0][1], color_table[0][2]);
                    break;

                case '3':                    /* 输入 3：蜂鸣器响 */
                    BEEP_On();
                    break;

                case '4':                    /* 输入 4：蜂鸣器不响 */
                    BEEP_Off();
                    break;

                default:                     /* 其他字符：忽略 */
                    break;
            }
        }

        /* ---- 2) 七色循环：SysTick 毫秒时间戳，满 500ms 切下一色 ---- */
        if (led_mode == 2)
        {
            if ((s_ms_tick - cycle_last) >= COLOR_PERIOD)
            {
                cycle_last = s_ms_tick;      /* 重置本色的起始时间戳 */

                color_idx++;
                if (color_idx >= COLOR_COUNT)
                {
                    color_idx = 0;           /* 七色走完，回到第一色循环 */
                }

                RGB_SetColor(color_table[color_idx][0],
                             color_table[color_idx][1],
                             color_table[color_idx][2]);
            }
        }
    }
}
