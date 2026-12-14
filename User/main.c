/*
 * 串口回响（Echo）程序
 * 功能：输出为 char 型；输入 1 个字符回显它；一次输入多个字符只回显最后一个
 * 硬件：USART1  TX=PA9  RX=PA10（板载 CH340 转 USB）
 * 参数：115200-8-N-1（波特率 115200、8 数据位、1 停止位、无校验、无流控）
 * 约束：只用单个 char 变量收发，不使用字符串、不使用数组
 */
#include "stm32f10x.h"

int main(void)
{
    char ch;                    /* 唯一的收发变量：存放字符（后来者覆盖前者，最后留最后一个） */
    volatile unsigned int t;    /* 超时计数（仅用于判断一批字符是否结束，不是收发变量） */
    GPIO_InitTypeDef gpio;      /* GPIO 初始化结构体：配置 PA9 / PA10 */
    USART_InitTypeDef usart;    /* 串口初始化结构体：配置 USART1 参数 */

    /* 第 1 步：开启 GPIOA 和 USART1 的时钟（使用外设前必须先使能时钟） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* 第 2 步：配置发送引脚 PA9 为复用推挽输出（USART1_TX） */
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 第 3 步：配置接收引脚 PA10 为浮空输入（USART1_RX） */
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* 第 4 步：设置串口参数：115200、8 位数据、1 位停止、无校验、无硬件流控、收发均使能 */
    usart.USART_BaudRate = 115200;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    /* 第 5 步：使能 USART1，串口开始工作 */
    USART_Cmd(USART1, ENABLE);

    /* 第 6 步：主循环，等待接收字符 */
    while (1)
    {
        /* 6.1 检测接收标志 RXNE：置位表示收到这一批的第 1 个字符 */
        if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == SET)
        {
            /* 6.2 读出第 1 个字符存入 char 变量（读数据寄存器会自动清 RXNE） */
            ch = (char)USART_ReceiveData(USART1);

            /* 6.3 启动超时计数，开始接收这一批的后续字符 */
            t = 0;

            /* 6.4 循环等待：每收到一个字符就覆盖 ch 并重新计时；
                   直到连续一段时间没有新字节，说明这一批结束 */
            while (t < 30000)
            {
                if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == SET)
                {
                    ch = (char)USART_ReceiveData(USART1);  /* 覆盖旧值，只保留最新字符 */
                    t = 0;                                  /* 收到新字符，重新计时 */
                }
                else
                {
                    t++;                                    /* 没有新字符，累计等待时间 */
                }
            }

            /* 6.5 这一批结束：等发送寄存器空后，把 ch（最后一个字符）发回，实现回显 */
            while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
            {
            }
            USART_SendData(USART1, (uint16_t)ch);
        }
    }
}
