/*
 * FreeRTOS V9.0.0 综合例程 - 野火指南者 STM32F103VET6 (72MHz)
 * ================================================================
 * 五个并发任务：
 *   1) 七色灯循环      : 红绿蓝黄紫青白，每色精准 500ms（K1 开/关）
 *   2) 蜂鸣器 SOS 节奏 : 摩尔斯 ... --- ...（K2 开/关）
 *   3) K1/K2 按键      : EXTI 中断 + 二值信号量 + 20ms 消抖
 *   4) 串口回显        : USART1 RXNE 中断 -> 队列 -> 收到 char 回 char
 *   5) 采样+串口上报   : DHT11(PE6) 每 2s 采温湿度并 printf 上报
 *
 * 外设/时基分工（关键，避免冲突）：
 *   SysTick : FreeRTOS 系统节拍 1ms（调度器接管，用户代码不可再改）
 *   TIM2    : 1us 自由计数器（72MHz/72=1MHz），专供 DHT11 延时，不开中断
 *   TIM3    : bsp_rgb 用于 RGB PWM（不冲突）
 *   USART1  : PA9=TX / PA10=RX，115200-8-N-1，printf 重定向 + RXNE 中断
 *   K1=PA0(EXTI0) / K2=PC13(EXTI13)，上升沿触发（按下接3V3高电平）
 *
 * 注：本工程未编译 stm32f10x_it.c，所有 ISR 写在 main.c；
 *     FreeRTOSConfig.h 已把 SVC/PendSV/SysTick 向量名映射到 port.c。
 */
#include "stm32f10x.h"
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "bsp_rgb.h"
#include "bsp_beep.h"

/* ---------- DHT11 引脚：DATA -> PE6 ---------- */
#define DHT11_PORT        GPIOE
#define DHT11_PIN         GPIO_Pin_6
#define DHT11_CLK         RCC_APB2Periph_GPIOE

/* ---------- 按键引脚 ---------- */
#define KEY1_PORT         GPIOA
#define KEY1_PIN          GPIO_Pin_0
#define KEY1_CLK          RCC_APB2Periph_GPIOA
#define KEY1_EXTI_LINE    EXTI_Line0
#define KEY1_IRQN         EXTI0_IRQn
#define KEY2_PORT         GPIOC
#define KEY2_PIN          GPIO_Pin_13
#define KEY2_CLK          RCC_APB2Periph_GPIOC
#define KEY2_EXTI_LINE    EXTI_Line13
#define KEY2_IRQN         EXTI15_10_IRQn
#define KEY_ON            Bit_SET

/* ---------- 全局句柄/状态 ---------- */
static QueueHandle_t      g_uart_queue;      /* 串口接收队列（字节） */
static SemaphoreHandle_t  g_key1_sem;        /* K1 按键二值信号量 */
static SemaphoreHandle_t  g_key2_sem;        /* K2 按键二值信号量 */
static SemaphoreHandle_t  g_print_mutex;     /* printf 互斥量 */

static volatile uint8_t   g_rainbow_on = 0u; /* 七色灯开关，K1 翻转 */
static volatile uint8_t   g_sos_on     = 0u; /* SOS 蜂鸣器开关，K2 翻转 */

#define UART_QUEUE_LEN    16U
#define KEY_DEBOUNCE_MS   20U

/* ---------- printf 重定向到 USART1 ---------- */
int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
    return ch;
}

/* ---------- USART1 初始化：115200-8-N-1，开 RXNE 中断 ---------- */
static void USART1_Config(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_9;                 /* PA9 = TX */
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10;                /* PA10 = RX */
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate = 115200;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    /* 中断优先级 12：数值 >= configMAX_SYSCALL(11)，可在 ISR 调用 FreeRTOS API */
    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 12;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

/* ---------- TIM2：1us 自由计数器（供 DHT11 延时，无中断） ---------- */
static void TIM2_us_Init(void)
{
    TIM_TimeBaseInitTypeDef tim;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = (uint16_t)(72U - 1U);   /* 72MHz/72 = 1MHz = 1us */
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_Period        = 0xFFFFU;                /* 16位自动重装载 */
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);

    TIM_SetCounter(TIM2, 0U);
    TIM_Cmd(TIM2, ENABLE);
}

static void delay_us(uint32_t us)
{
    uint16_t start = (uint16_t)TIM2->CNT;
    /* 用 16 位差值，自动处理 TIM2 计数回绕 */
    while ((uint16_t)(TIM2->CNT - start) < (uint16_t)us)
    {
    }
}

/* ---------- DHT11 驱动（时序逻辑保持原样，仅延时源换成 TIM2） ---------- */
#define DHT11_OUT_0()   GPIO_ResetBits(DHT11_PORT, DHT11_PIN)
#define DHT11_OUT_1()   GPIO_SetBits(DHT11_PORT, DHT11_PIN)
#define DHT11_IN()      GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN)

static void DHT11_IO_Out(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = DHT11_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &g);
}

static void DHT11_IO_In(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = DHT11_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DHT11_PORT, &g);
}

static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT11_CLK, ENABLE);
    DHT11_IO_Out();
    DHT11_OUT_1();
}

static void DHT11_Start(void)
{
    DHT11_IO_Out();
    DHT11_OUT_0();
    delay_us(20000U);                 /* 拉低 20ms */
    DHT11_OUT_1();
    delay_us(30U);
    DHT11_IO_In();
}

static uint8_t DHT11_WaitAck(void)
{
    uint16_t retry = 0;
    while (DHT11_IN() != 0)
    {
        if (++retry > 500U) { return 1; }
        delay_us(1U);
    }
    retry = 0;
    while (DHT11_IN() == 0)
    {
        if (++retry > 500U) { return 1; }
        delay_us(1U);
    }
    retry = 0;
    while (DHT11_IN() != 0)
    {
        if (++retry > 500U) { return 1; }
        delay_us(1U);
    }
    return 0;
}

static uint8_t DHT11_ReadByte(void)
{
    uint8_t i, dat = 0;
    uint16_t retry;
    for (i = 0; i < 8U; i++)
    {
        retry = 0;
        while (DHT11_IN() != 0) { if (++retry > 500U) { break; } delay_us(1U); }
        retry = 0;
        while (DHT11_IN() == 0) { if (++retry > 500U) { break; } delay_us(1U); }
        delay_us(40U);
        dat <<= 1;
        if (DHT11_IN() != 0) { dat |= 1U; }
    }
    return dat;
}

/* 读取 5 字节；读取期间关中断保护时序（约几 ms，不影响 us 计数） */
static uint8_t DHT11_Read(uint8_t *buf)
{
    uint8_t i, sum;
    DHT11_Start();
    if (DHT11_WaitAck() != 0U) { return 1; }

    taskENTER_CRITICAL();
    for (i = 0; i < 5U; i++)
    {
        buf[i] = DHT11_ReadByte();
    }
    taskEXIT_CRITICAL();

    sum = (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]);
    return (sum == buf[4]) ? 0U : 2U;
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

    nvic.NVIC_IRQChannelPreemptionPriority = 12;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;

    nvic.NVIC_IRQChannel = KEY1_IRQN;
    NVIC_Init(&nvic);
    nvic.NVIC_IRQChannel = KEY2_IRQN;
    NVIC_Init(&nvic);
}

/* ================= 中断服务函数 ================= */

/* 串口接收：ISR 里只入队，不做耗时操作 */
void USART1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t ch;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);   /* 读 DR 自动清 RXNE */
        xQueueSendFromISR(g_uart_queue, &ch, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* K1：PA0 -> EXTI0 */
void EXTI0_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if ((EXTI->PR & KEY1_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY1_EXTI_LINE;
        xSemaphoreGiveFromISR(g_key1_sem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* K2：PC13 -> EXTI13 */
void EXTI15_10_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if ((EXTI->PR & KEY2_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY2_EXTI_LINE;
        xSemaphoreGiveFromISR(g_key2_sem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* ================= 任务 1：七色灯 ================= */
static const uint8_t s_rainbow[7][3] = {
    {255u,   0u,   0u},   /* 红 */
    {  0u, 255u,   0u},   /* 绿 */
    {  0u,   0u, 255u},   /* 蓝 */
    {255u, 255u,   0u},   /* 黄 */
    {255u,   0u, 255u},   /* 紫 */
    {  0u, 255u, 255u},   /* 青 */
    {255u, 255u, 255u}    /* 白 */
};

static void Task_Rainbow(void *pvParameters)
{
    uint8_t idx = 0u;
    (void)pvParameters;

    for (;;)
    {
        if (g_rainbow_on)
        {
            RGB_SetColor(s_rainbow[idx][0], s_rainbow[idx][1], s_rainbow[idx][2]);
            idx++;
            if (idx >= 7U) { idx = 0u; }
            vTaskDelay(500U / portTICK_PERIOD_MS);   /* 精准 500ms */
        }
        else
        {
            RGB_SetColor(0u, 0u, 0u);
            vTaskDelay(100U / portTICK_PERIOD_MS);
        }
    }
}

/* ================= 任务 2：蜂鸣器 SOS ================= */
#define SOS_UNIT_MS   100U

static void Morse_Dot(void)
{
    BEEP_On();  vTaskDelay(SOS_UNIT_MS / portTICK_PERIOD_MS);
    BEEP_Off(); vTaskDelay(SOS_UNIT_MS / portTICK_PERIOD_MS);
}
static void Morse_Dash(void)
{
    BEEP_On();  vTaskDelay(3U * SOS_UNIT_MS / portTICK_PERIOD_MS);
    BEEP_Off(); vTaskDelay(SOS_UNIT_MS / portTICK_PERIOD_MS);
}
static void Morse_Gap(uint8_t units)
{
    vTaskDelay(((TickType_t)units) * SOS_UNIT_MS / portTICK_PERIOD_MS);
}
static void Morse_S(void) { Morse_Dot(); Morse_Dot(); Morse_Dot(); }
static void Morse_O(void) { Morse_Dash(); Morse_Dash(); Morse_Dash(); }

static void Task_SOS(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        if (g_sos_on)
        {
            Morse_S();  Morse_Gap(3);   /* ... */
            Morse_O();  Morse_Gap(3);   /* --- */
            Morse_S();  Morse_Gap(7);   /* ... */
        }
        else
        {
            BEEP_Off();
            vTaskDelay(100U / portTICK_PERIOD_MS);
        }
    }
}

/* ================= 任务 3：按键处理（消抖 + 控制） ================= */
static void Task_Key(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        /* K1：切七色灯（非阻塞查询，避免卡在单键上漏掉另一键） */
        if (xSemaphoreTake(g_key1_sem, 0) == pdTRUE)
        {
            vTaskDelay(KEY_DEBOUNCE_MS / portTICK_PERIOD_MS);   /* 消抖 */
            if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == KEY_ON)
            {
                g_rainbow_on = (uint8_t)!g_rainbow_on;
                xSemaphoreTake(g_print_mutex, portMAX_DELAY);
                printf("[KEY1] Rainbow %s\r\n", g_rainbow_on ? "ON" : "OFF");
                xSemaphoreGive(g_print_mutex);
            }
            EXTI->PR = KEY1_EXTI_LINE;             /* 丢弃抖动残留挂起 */
            xSemaphoreTake(g_key1_sem, 0);         /* 清空消抖期新事件 */
        }

        /* K2：切蜂鸣器 SOS */
        if (xSemaphoreTake(g_key2_sem, 0) == pdTRUE)
        {
            vTaskDelay(KEY_DEBOUNCE_MS / portTICK_PERIOD_MS);
            if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == KEY_ON)
            {
                g_sos_on = (uint8_t)!g_sos_on;
                if (!g_sos_on) { BEEP_Off(); }
                xSemaphoreTake(g_print_mutex, portMAX_DELAY);
                printf("[KEY2] BEEP SOS %s\r\n", g_sos_on ? "ON" : "OFF");
                xSemaphoreGive(g_print_mutex);
            }
            EXTI->PR = KEY2_EXTI_LINE;
            xSemaphoreTake(g_key2_sem, 0);
        }

        vTaskDelay(5U / portTICK_PERIOD_MS);   /* 让出 CPU，降低轮询开销 */
    }
}

/* ================= 任务 4：串口回显（char 收一个回一个） ================= */
static void Task_UartEcho(void *pvParameters)
{
    uint8_t ch;
    (void)pvParameters;
    for (;;)
    {
        if (xQueueReceive(g_uart_queue, &ch, portMAX_DELAY) == pdTRUE)
        {
            xSemaphoreTake(g_print_mutex, portMAX_DELAY);
            while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
            USART_SendData(USART1, (uint16_t)ch);
            xSemaphoreGive(g_print_mutex);
        }
    }
}

/* ================= 任务 5：DHT11 采样 + 串口上报 ================= */
static void Task_DHT11(void *pvParameters)
{
    uint8_t buf[5];
    uint8_t ret;
    (void)pvParameters;

    vTaskDelay(2000U / portTICK_PERIOD_MS);    /* 上电稳定 2s */

    for (;;)
    {
        ret = DHT11_Read(buf);

        xSemaphoreTake(g_print_mutex, portMAX_DELAY);
        if (ret == 0U)
        {
            uint8_t neg = (buf[3] & 0x80U) ? 1U : 0U;
            uint8_t td  = buf[3] & 0x7FU;
            printf("Temp: %s%d.%d C   Humi: %d.%d %%RH\r\n",
                   neg ? "-" : " ", buf[2], td, buf[0], buf[1]);
        }
        else if (ret == 1U)
        {
            printf("DHT11: no response (DATA=PE6, 4.7k pull-up)\r\n");
        }
        else
        {
            printf("DHT11: checksum error, raw=%02X %02X %02X %02X %02X\r\n",
                   buf[0], buf[1], buf[2], buf[3], buf[4]);
        }
        xSemaphoreGive(g_print_mutex);

        vTaskDelay(2000U / portTICK_PERIOD_MS);   /* 采样间隔 >= 2s */
    }
}

/* ================= main：创建资源与任务，启动调度器 ================= */
int main(void)
{
    /* FreeRTOS Cortex-M3 要求全部 4 位用作抢占优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    USART1_Config();
    TIM2_us_Init();
    DHT11_Init();
    RGB_Init();
    BEEP_Init();
    KEY_EXTI_Init();

    printf("\r\n==== FreeRTOS 5 Tasks Ready ====\r\n");
    printf("Task: Rainbow(500ms) / SOS / KEY1-KEY2 / UART-Echo / DHT11-2s\r\n");
    printf("K1: rainbow on/off, K2: beep SOS on/off, 115200-8-N-1\r\n");

    /* 创建内核资源 */
    g_uart_queue  = xQueueCreate(UART_QUEUE_LEN, sizeof(uint8_t));
    g_key1_sem    = xSemaphoreCreateBinary();
    g_key2_sem    = xSemaphoreCreateBinary();
    g_print_mutex = xSemaphoreCreateMutex();

    /* 创建五个任务（优先级 2~3，栈 128~256 words） */
    xTaskCreate(Task_Rainbow,  "Rainbow", 128, NULL, 2, NULL);
    xTaskCreate(Task_SOS,      "SOS",     128, NULL, 2, NULL);
    xTaskCreate(Task_Key,      "KEY",     128, NULL, 3, NULL);
    xTaskCreate(Task_UartEcho, "Echo",    128, NULL, 3, NULL);
    xTaskCreate(Task_DHT11,    "DHT11",   256, NULL, 2, NULL);

    vTaskStartScheduler();    /* 启动后不会返回 */

    for (;;)
    {
    }
}
