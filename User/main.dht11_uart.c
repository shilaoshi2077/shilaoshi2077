/*
 * DHT11 温湿度采集 -> USART1 串口助手显示
 * ------------------------------------------------------------------
 * 1) DHT11 数据脚 DATA 接 PE6（野火指南者标准接法），单总线，需 4.7k 上拉。
 * 2) 时序严格按奥松 DHT11 说明书：
 *      主机起始：拉低 20ms -> 释放 -> 等传感器响应(低83us+高87us)
 *      数据：40bit(高位先传)=湿度整数+湿度小数+温度整数+温度小数(bit7符号)+校验
 *      每 bit：54us 低 + 24us(0)/71us(1) 高；校验=前4字节之和
 *      采样间隔 >= 2s（上电也要先等 2s）
 * 3) us/ms 延时用 SysTick 轮询（初始化一次为 1us 时基，不启用中断），
 *    不占用中断资源，和串口收发的 NVIC 互不干扰。
 * 4) USART1 115200-8-N-1，printf 重定向，把温湿度打印到串口助手。
 *
 * 【修复记录】原读位只等"低变高"，连续 bit=1 时会错位导致校验失败；
 *            现改为每位"先等变低 -> 再等变高 -> 延时40us判断"，逐位重新同步。
 */
#include "stm32f10x.h"
#include <stdio.h>

/* ---------- DHT11 引脚定义：DATA -> PE6 ---------- */
#define DHT11_GPIO_PORT   GPIOE
#define DHT11_GPIO_PIN    GPIO_Pin_6
#define DHT11_GPIO_CLK    RCC_APB2Periph_GPIOE
#define DHT11_OUT_0()     GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_OUT_1()     GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_IN()        GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)

/* ---------- printf 重定向到 USART1 ---------- */
int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
    return ch;
}

/* ---------- 精准延时：SysTick 初始化为 1us 时基，轮询 COUNTFLAG ----------
 * SystemCoreClock=72MHz -> LOAD=71 -> 72 个时钟 = 1us。
 * 只初始化一次，避免每次重装带来的指令开销；不使能 TICKINT，不占用中断。
 */
static void SysTick_us_Init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000000U) - 1U;   /* 71 -> 1us */
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void delay_us(uint32_t us)
{
    uint32_t i;

    for (i = 0; i < us; i++)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }
}

static void delay_ms(uint32_t ms)
{
    while (ms-- > 0U)
    {
        delay_us(1000U);
    }
}

/* ---------- IO 方向切换：输出推挽 / 浮空输入 ---------- */
static void DHT11_IO_Out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

static void DHT11_IO_In(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

/* ---------- DHT11 初始化：开时钟，空闲时输出高 ---------- */
static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);

    DHT11_IO_Out();
    DHT11_OUT_1();        /* 空闲状态：总线高电平（靠外部 4.7k 上拉） */
}

/* ---------- 发送起始信号：拉低 20ms，释放 30us ---------- */
static void DHT11_Start(void)
{
    DHT11_IO_Out();
    DHT11_OUT_0();
    delay_ms(20U);        /* Tbe: 18~30ms */
    DHT11_OUT_1();
    delay_us(30U);        /* Tgo: 10~35us */
    DHT11_IO_In();        /* 切输入，等待传感器响应 */
}

/* ---------- 等待传感器响应：低 83us + 高 87us，返回 0=正常 ---------- */
static uint8_t DHT11_WaitAck(void)
{
    uint16_t retry = 0;

    /* 等总线被传感器拉低（响应低开始） */
    while (DHT11_IN() != 0)
    {
        retry++;
        if (retry > 500U) { return 1; }   /* 超时保护：没接传感器时不会死等 */
        delay_us(1U);
    }

    /* 等响应低电平结束（变高） */
    retry = 0;
    while (DHT11_IN() == 0)
    {
        retry++;
        if (retry > 500U) { return 1; }
        delay_us(1U);
    }

    /* 等响应高电平结束（变低，紧接着第一位数据） */
    retry = 0;
    while (DHT11_IN() != 0)
    {
        retry++;
        if (retry > 500U) { return 1; }
        delay_us(1U);
    }

    return 0;
}

/* ---------- 读 1 字节（8bit，高位先传） ---------- */
static uint8_t DHT11_ReadByte(void)
{
    uint8_t i;
    uint8_t dat = 0;
    uint16_t retry;

    for (i = 0; i < 8U; i++)
    {
        /* ① 等低电平到来：每个 bit 都以 54us 低电平开始，逐位重新同步，
         *    避免连续 bit=1 时高电平未结束就误判下一位 */
        retry = 0;
        while (DHT11_IN() != 0)
        {
            retry++;
            if (retry > 500U) { break; }
            delay_us(1U);
        }

        /* ② 等低电平结束（变高） */
        retry = 0;
        while (DHT11_IN() == 0)
        {
            retry++;
            if (retry > 500U) { break; }
            delay_us(1U);
        }

        /* ③ 延时 40us 后判电平：
         *    bit=0 -> 高电平仅 24us，此时已变低，读到 0
         *    bit=1 -> 高电平 71us，此时仍高，读到 1 */
        delay_us(40U);

        dat <<= 1;
        if (DHT11_IN() != 0)
        {
            dat |= 1U;
        }
    }

    return dat;
}

/* ---------- 读取一次完整数据：返回 0=成功并校验通过 ----------
 * out_buf 用于失败时打印原始 5 字节，便于排查时序问题
 */
static uint8_t DHT11_Read(uint8_t *humi_int, uint8_t *humi_dec,
                          uint8_t *temp_int, uint8_t *temp_dec,
                          uint8_t *out_buf)
{
    uint8_t i;
    uint8_t sum;

    DHT11_Start();

    if (DHT11_WaitAck() != 0U)
    {
        return 1;         /* 传感器无响应 */
    }

    /* 连续读 5 字节 = 40bit */
    for (i = 0; i < 5U; i++)
    {
        out_buf[i] = DHT11_ReadByte();
    }

    /* 校验：前 4 字节之和 = 第 5 字节 */
    sum = (uint8_t)(out_buf[0] + out_buf[1] + out_buf[2] + out_buf[3]);
    if (sum != out_buf[4])
    {
        return 2;         /* 校验失败，舍弃本次数据 */
    }

    *humi_int = out_buf[0];
    *humi_dec = out_buf[1];
    *temp_int = out_buf[2];
    *temp_dec = out_buf[3];

    return 0;
}

/* ---------- USART1 配置：PA9=TX / PA10=RX，115200-8-N-1 ---------- */
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx;   /* 只发送：上位机只需显示 */
    USART_Init(USART1, &USART_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/* ---------- 主程序 ---------- */
int main(void)
{
    uint8_t humi_int, humi_dec;
    uint8_t temp_int, temp_dec;
    uint8_t neg;
    uint8_t ret;
    uint8_t raw[5];       /* 原始 5 字节，失败时打印 */

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    SysTick_us_Init();    /* 1us 时基（轮询，不开中断） */
    USART1_Config();      /* 串口助手 115200-8-N-1 */
    DHT11_Init();         /* DHT11 DATA -> PE6 */

    printf("\r\n==== DHT11 test (DATA=PE6) 115200-8-N-1 ====\r\n");

    delay_ms(2000U);      /* 上电后等待 >=2s，让传感器稳定 */

    while (1)
    {
        ret = DHT11_Read(&humi_int, &humi_dec, &temp_int, &temp_dec, raw);

        if (ret == 0U)
        {
            /* 温度低 8 位 bit7 = 1 表示负温度 */
            neg = (temp_dec & 0x80U) ? 1U : 0U;
            temp_dec &= 0x7FU;

            printf("Temp: %s%d.%d C   Humi: %d.%d %%RH\r\n",
                   (neg != 0U) ? "-" : " ",
                   temp_int, temp_dec,
                   humi_int, humi_dec);
        }
        else if (ret == 1U)
        {
            printf("DHT11: no response, check wiring (DATA=PE6, 4.7k pull-up)\r\n");
        }
        else
        {
            printf("DHT11: checksum error, raw=%02X %02X %02X %02X %02X\r\n",
                   raw[0], raw[1], raw[2], raw[3], raw[4]);
        }

        delay_ms(2000U);  /* 采样间隔 >=2s（说明书 TS >= 2s） */
    }
}
