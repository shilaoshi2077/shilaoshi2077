/*
 * DHT11 温湿度采集(USART1 显示) + 按键控制七色灯/蜂鸣器
 * ------------------------------------------------------------------
 * 保留的传感器功能：
 *   DHT11 DATA -> PE6，单总线，需 4.7k 上拉；每 2s 读一次 40bit
 *   (湿度整数/小数 + 温度整数/小数(bit7符号) + 校验)，printf 到串口助手。
 *   时序与读位逻辑保持原样（SysTick 轮询 1us 延时，不启用中断）。
 *
 * 新增按键功能：
 *   K1 / KEY1 -> PA0  -> EXTI Line0 ，按下接 3V3(高电平)，上升沿触发
 *       -> 按一下：开启七色灯循环；再按一下：关闭(全灭)
 *   K2 / KEY2 -> PC13 -> EXTI Line13，按下接 3V3(高电平)，上升沿触发
 *       -> 按一下：蜂鸣器响；再按一下：不响
 *
 * 定时器分工（互不冲突）：
 *   SysTick : 1us 轮询时基，专供 DHT11 延时（无中断）
 *   TIM2    : 1ms 中断时基，供七色灯 500ms 切色 + DHT11 2s 周期计时
 *
 * 中断说明：工程未编译 stm32f10x_it.c / stm32f10x_exti.c，
 *   所有 ISR 直接写在 main.c，EXTI 用寄存器配置，无需改工程结构。
 */
#include "stm32f10x.h"
#include <stdio.h>
#include "bsp_rgb.h"
#include "bsp_beep.h"

/* ---------- DHT11 引脚定义：DATA -> PE6 ---------- */
#define DHT11_GPIO_PORT   GPIOE
#define DHT11_GPIO_PIN    GPIO_Pin_6
#define DHT11_GPIO_CLK    RCC_APB2Periph_GPIOE
#define DHT11_OUT_0()     GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_OUT_1()     GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_IN()        GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)

/* ---------- 按键引脚定义 ---------- */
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

/* ---------- 全局标志/时基（ISR 写，主循环读，volatile 防止优化） ---------- */
static volatile uint8_t  s_key1_event = 0u;   /* K1 按下事件 */
static volatile uint8_t  s_key2_event = 0u;   /* K2 按下事件 */
static volatile uint32_t s_ms_tick    = 0u;   /* TIM2 累加的毫秒时基 */

/* 七色灯状态（主循环内使用，ISR 不碰） */
static const uint8_t s_rainbow[7][3] = {
    {255u,   0u,   0u},   /* 红 */
    {  0u, 255u,   0u},   /* 绿 */
    {  0u,   0u, 255u},   /* 蓝 */
    {255u, 255u,   0u},   /* 黄 */
    {255u,   0u, 255u},   /* 紫 */
    {  0u, 255u, 255u},   /* 青 */
    {255u, 255u, 255u}    /* 白 */
};
#define RAINBOW_COLOR_NUM  7U
#define COLOR_INTERVAL_MS  500U    /* 每色精准 500ms */
#define DHT11_INTERVAL_MS  2000U   /* DHT11 采样间隔 >=2s */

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
 * 只初始化一次；不使能 TICKINT，不占用中断，专供 DHT11 时序使用。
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

    while (DHT11_IN() != 0)
    {
        retry++;
        if (retry > 500U) { return 1; }
        delay_us(1U);
    }

    retry = 0;
    while (DHT11_IN() == 0)
    {
        retry++;
        if (retry > 500U) { return 1; }
        delay_us(1U);
    }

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
        /* ① 等低电平到来：每个 bit 以 54us 低电平开始，逐位重新同步 */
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

        /* ③ 延时 40us 后判电平：bit=0 高仅24us已变低；bit=1 高71us仍高 */
        delay_us(40U);

        dat <<= 1;
        if (DHT11_IN() != 0)
        {
            dat |= 1U;
        }
    }

    return dat;
}

/* ---------- 读取一次完整数据：返回 0=成功并校验通过 ---------- */
static uint8_t DHT11_Read(uint8_t *humi_int, uint8_t *humi_dec,
                          uint8_t *temp_int, uint8_t *temp_dec,
                          uint8_t *out_buf)
{
    uint8_t i;
    uint8_t sum;

    DHT11_Start();

    if (DHT11_WaitAck() != 0U)
    {
        return 1;
    }

    for (i = 0; i < 5U; i++)
    {
        out_buf[i] = DHT11_ReadByte();
    }

    sum = (uint8_t)(out_buf[0] + out_buf[1] + out_buf[2] + out_buf[3]);
    if (sum != out_buf[4])
    {
        return 2;
    }

    *humi_int = out_buf[0];
    *humi_dec = out_buf[1];
    *temp_int = out_buf[2];
    *temp_dec = out_buf[3];

    return 0;
}

/* ---------- USART1 配置：PA9=TX / PA10=RX，115200-8-N-1（只 TX） ---------- */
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
    USART_InitStructure.USART_Mode = USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/* ---------- TIM2：1ms 更新中断，作为七色灯/DHT11 周期时基 ----------
 * APB1 上 TIM2 时钟为 72MHz：72/(72)*(1000) = 1000Hz = 1ms
 */
static void TIM2_Config_1ms(void)
{
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = (uint16_t)(72U - 1U);
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_Period        = (uint16_t)(1000U - 1U);
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);

    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    nvic.NVIC_IRQChannel                   = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0x02;
    nvic.NVIC_IRQChannelSubPriority        = 0x02;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

/* ---------- 按键 GPIO + EXTI + NVIC 初始化 ---------- */
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef gpio;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK | RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);

    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

    EXTI->IMR  |=  (KEY1_EXTI_LINE | KEY2_EXTI_LINE);
    EXTI->RTSR |=  (KEY1_EXTI_LINE | KEY2_EXTI_LINE);
    EXTI->FTSR &= ~(KEY1_EXTI_LINE | KEY2_EXTI_LINE);
    EXTI->PR = (KEY1_EXTI_LINE | KEY2_EXTI_LINE);

    nvic.NVIC_IRQChannel                   = KEY1_IRQ_CHANNEL;
    nvic.NVIC_IRQChannelPreemptionPriority = 0x01;
    nvic.NVIC_IRQChannelSubPriority        = 0x01;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel                   = KEY2_IRQ_CHANNEL;
    NVIC_Init(&nvic);
}

/* ---------- 中断服务函数：只置标志，不做耗时操作 ---------- */

/* K1：PA0 -> EXTI Line0 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & KEY1_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY1_EXTI_LINE;
        s_key1_event = 1u;
    }
}

/* K2：PC13 -> EXTI Line13 */
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & KEY2_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY2_EXTI_LINE;
        s_key2_event = 1u;
    }
}

/* TIM2：1ms 到，毫秒计数 +1 */
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        s_ms_tick++;
    }
}

/* ---------- 主程序（非阻塞） ---------- */
int main(void)
{
    uint8_t humi_int, humi_dec;
    uint8_t temp_int, temp_dec;
    uint8_t neg;
    uint8_t ret;
    uint8_t raw[5];
    uint32_t dht11_last = 0u;      /* 上次 DHT11 采集的 ms 时刻 */
    uint32_t color_last = 0u;      /* 上次切色的 ms 时刻 */
    uint8_t  color_idx  = 0u;      /* 当前颜色序号 */
    uint8_t  rainbow_on = 0u;      /* 七色灯开关：0 灭 / 1 循环 */
    uint8_t  beep_on    = 0u;      /* 蜂鸣器开关 */

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    SysTick_us_Init();    /* DHT11 专用 1us 时基（无中断） */
    USART1_Config();      /* 串口助手 115200-8-N-1 */
    DHT11_Init();         /* DHT11 DATA -> PE6 */
    RGB_Init();           /* 七色灯 PB5/PB0/PB1 */
    BEEP_Init();          /* 蜂鸣器 PA8 */
    TIM2_Config_1ms();    /* 1ms 中断时基 */
    KEY_EXTI_Init();      /* K1=PA0 / K2=PC13 上升沿中断 */

    RGB_SetColor(0u, 0u, 0u);   /* 初始全灭 */
    BEEP_Off();                 /* 初始蜂鸣器不响 */

    printf("\r\n==== DHT11 + KEY1 Rainbow + KEY2 BEEP ====\r\n");
    printf("K1: rainbow on/off (500ms per color), K2: beep on/off\r\n");

    dht11_last = s_ms_tick;     /* 从上电时刻开始计 2s */

    while (1)
    {
        /* ===== 1. K1：开/关七色灯 ===== */
        if (s_key1_event)
        {
            s_key1_event = 0u;
            delay_ms(KEY_DEBOUNCE_MS);   /* 软件消抖，用 SysTick us 延时 */

            if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == KEY_ON)
            {
                rainbow_on = (uint8_t)!rainbow_on;
                if (rainbow_on)
                {
                    color_idx = 0u;
                    color_last = s_ms_tick;
                    RGB_SetColor(s_rainbow[0][0], s_rainbow[0][1], s_rainbow[0][2]);
                    printf("K1: rainbow ON\r\n");
                }
                else
                {
                    RGB_SetColor(0u, 0u, 0u);
                    printf("K1: rainbow OFF\r\n");
                }
            }
            EXTI->PR = KEY1_EXTI_LINE;      /* 清掉消抖窗口内的抖动挂起 */
            s_key1_event = 0u;
        }

        /* ===== 2. K2：开/关蜂鸣器 ===== */
        if (s_key2_event)
        {
            s_key2_event = 0u;
            delay_ms(KEY_DEBOUNCE_MS);

            if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == KEY_ON)
            {
                beep_on = (uint8_t)!beep_on;
                if (beep_on)
                {
                    BEEP_On();
                    printf("K2: BEEP ON\r\n");
                }
                else
                {
                    BEEP_Off();
                    printf("K2: BEEP OFF\r\n");
                }
            }
            EXTI->PR = KEY2_EXTI_LINE;
            s_key2_event = 0u;
        }

        /* ===== 3. 七色灯：开启时每 500ms 精准切一色 ===== */
        if ((rainbow_on != 0u) && ((s_ms_tick - color_last) >= COLOR_INTERVAL_MS))
        {
            color_last = s_ms_tick;
            color_idx++;
            if (color_idx >= RAINBOW_COLOR_NUM)
            {
                color_idx = 0u;
            }
            RGB_SetColor(s_rainbow[color_idx][0],
                         s_rainbow[color_idx][1],
                         s_rainbow[color_idx][2]);
        }

        /* ===== 4. DHT11：每 2s 采集一次（读取期间关中断保护时序） ===== */
        if ((s_ms_tick - dht11_last) >= DHT11_INTERVAL_MS)
        {
            dht11_last = s_ms_tick;

            __disable_irq();                 /* 读数据时关中断，避免时序被打断 */
            ret = DHT11_Read(&humi_int, &humi_dec, &temp_int, &temp_dec, raw);
            __enable_irq();

            if (ret == 0U)
            {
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
        }
    }
}
