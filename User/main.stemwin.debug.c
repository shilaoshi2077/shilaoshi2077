/*
 * FreeRTOS V9.0.0 + STemWin 综合例程 - 野火指南者 STM32F103ZE (72MHz)
 * ================================================================
 * 保留原五个功能 + 新增屏幕显示（共 6 个任务）：
 *   1) 七色灯循环      : 红绿蓝黄紫青白，每色 500ms（自动循环）
 *   2) 蜂鸣器 SOS 节奏 : 摩尔斯 ... --- ...（K2 开/关）
 *   3) K1/K2 按键      : EXTI 中断 + 二值信号量 + 20ms 消抖
 *                         K1 = 切换屏幕页面；K2 = 蜂鸣器 SOS 开关
 *   4) 串口回显        : USART1 RXNE 中断 -> 队列 -> 收到 char 回 char
 *   5) 采样+串口上报   : DHT11(PE6) 每 2s 采温湿度并 printf 上报
 *   6) GUI 显示        : STemWin 驱动 ILI9341(FSMC) 屏幕
 *                         页0 = 姓名/学号；页1 = 温湿度（每 2s 刷新）
 *
 * 屏幕：ILI9341 240x320，FSMC Bank1 NE1，背光 PD12，复位 PE1
 * 中文：16x16 点阵自绘（GBK 编码），不占 GUI 内存
 *
 * 时基分工：
 *   SysTick : FreeRTOS 1ms 节拍
 *   TIM2    : 1us 自由计数器，专供 DHT11 延时
 *   TIM3    : bsp_rgb RGB PWM
 */
#include "stm32f10x.h"
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "bsp_rgb.h"
#include "bsp_beep.h"
#include "GUI.h"
#include "FontChinese.h"
#include "./lcd/bsp_ili9341_lcd_emwin.h"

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

/* ---------- 中文字符串（GBK 字节转义，与文件编码无关） ---------- */
static const unsigned char S_INFO[]   = "\xD0\xD5\xC3\xFB\xA3\xBA\xCA\xAF\xBE\xB0\xCE\xC4"; /* 姓名：石景文 */
static const unsigned char S_ID[]     = "\xD1\xA7\xBA\xC5\xA3\xBA";                         /* 学号： */
static const unsigned char S_IDNUM[]  = "249051191030";
static const unsigned char S_TEMP[]   = "\xCE\xC2\xB6\xC8\xA3\xBA";                         /* 温度： */
static const unsigned char S_HUMI[]   = "\xCA\xAA\xB6\xC8\xA3\xBA";                         /* 湿度： */
static const unsigned char S_TITLE[]  = "\xCE\xC2\xCA\xAA\xB6\xC8\xBC\xE0\xB2\xE2";         /* 温湿度监测 */
static const unsigned char S_TIP[]    = "\xB0\xB4\x4B\x31\xC7\xD0\xBB\xBB";                 /* 按K1切换 */

/* ---------- 全局句柄/状态 ---------- */
static QueueHandle_t      g_uart_queue;
static SemaphoreHandle_t  g_key1_sem;
static SemaphoreHandle_t  g_key2_sem;
static SemaphoreHandle_t  g_print_mutex;

static volatile uint8_t   g_page      = 0u; /* 屏幕页面：0=个人信息 1=温湿度 */
static volatile uint8_t   g_sos_on    = 0u; /* SOS 蜂鸣器开关，K2 翻转 */

/* DHT11 最新数据：供 GUI 与串口共用 */
static volatile uint8_t   g_temp_i = 0u, g_temp_d = 0u, g_humi_i = 0u, g_humi_d = 0u;
static volatile uint8_t   g_dht_ok  = 0u;  /* 1=数据有效 0=无效 */

#define UART_QUEUE_LEN    16U
#define KEY_DEBOUNCE_MS   20U

/* ---------- printf 重定向到 USART1 ---------- */
int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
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
    tim.TIM_Period        = 0xFFFFU;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);

    TIM_SetCounter(TIM2, 0U);
    TIM_Cmd(TIM2, ENABLE);
}

static void delay_us(uint32_t us)
{
    uint16_t start = (uint16_t)TIM2->CNT;
    while ((uint16_t)(TIM2->CNT - start) < (uint16_t)us) {}
}

/* ---------- DHT11 驱动（时序逻辑保持原样） ---------- */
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
    while (DHT11_IN() != 0) { if (++retry > 500U) { return 1; } delay_us(1U); }
    retry = 0;
    while (DHT11_IN() == 0) { if (++retry > 500U) { return 1; } delay_us(1U); }
    retry = 0;
    while (DHT11_IN() != 0) { if (++retry > 500U) { return 1; } delay_us(1U); }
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

static uint8_t DHT11_Read(uint8_t *buf)
{
    uint8_t i, sum;
    DHT11_Start();
    if (DHT11_WaitAck() != 0U) { return 1; }

    taskENTER_CRITICAL();
    for (i = 0; i < 5U; i++) { buf[i] = DHT11_ReadByte(); }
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
void USART1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t ch;
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);
        xQueueSendFromISR(g_uart_queue, &ch, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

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

/* ================= 任务 1：七色灯自动循环（500ms） ================= */
static void Task_Rainbow(void *pvParameters)
{
    static const uint32_t color[7] = {
        0xFF0000u, /* 红 */
        0x00FF00u, /* 绿 */
        0x0000FFu, /* 蓝 */
        0xFFFF00u, /* 黄 */
        0xFF00FFu, /* 紫 */
        0x00FFFFu, /* 青 */
        0xFFFFFFu  /* 白 */
    };
    uint8_t idx = 0;
    (void)pvParameters;
    for (;;)
    {
        RGB_SetColor((uint8_t)(color[idx] >> 16),
                     (uint8_t)(color[idx] >> 8),
                     (uint8_t)(color[idx]));
        idx = (uint8_t)((idx + 1U) % 7U);
        vTaskDelay(500U / portTICK_PERIOD_MS);   /* 精准 500ms */
    }
}

/* ================= 任务 2：蜂鸣器 SOS（K2 开关） ================= */
static void Task_SOS(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        if (g_sos_on)
        {
            /* S: 短 短 短 */
            BEEP_On(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_On(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_On(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(350 / portTICK_PERIOD_MS);
            /* O: 长 长 长 */
            BEEP_On(); vTaskDelay(450 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_On(); vTaskDelay(450 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_On(); vTaskDelay(450 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(350 / portTICK_PERIOD_MS);
            /* S: 短 短 短 */
            BEEP_On(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_On(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_On(); vTaskDelay(150 / portTICK_PERIOD_MS);
            BEEP_Off(); vTaskDelay(1000 / portTICK_PERIOD_MS);
        }
        else
        {
            BEEP_Off();
            vTaskDelay(200 / portTICK_PERIOD_MS);
        }
    }
}

/* ================= 任务 3：按键（K1 切屏，K2 蜂鸣器） ================= */
static void Task_Key(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        /* K1：切换屏幕页面 */
        if (xSemaphoreTake(g_key1_sem, 0) == pdTRUE)
        {
            vTaskDelay(KEY_DEBOUNCE_MS / portTICK_PERIOD_MS);
            if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == KEY_ON)
            {
                g_page = (uint8_t)(g_page + 1U) % 2U;
                xSemaphoreTake(g_print_mutex, portMAX_DELAY);
                printf("[KEY1] pressed! Screen page = %d\r\n", g_page);
                xSemaphoreGive(g_print_mutex);
            }
            else
            {
                /* 抖动或阻值噪声：仍打印一次，便于确认中断确实进来了 */
                printf("[KEY1] IRQ but level low (debounced out)\r\n");
            }
            EXTI->PR = KEY1_EXTI_LINE;
            xSemaphoreTake(g_key1_sem, 0);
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

        vTaskDelay(5U / portTICK_PERIOD_MS);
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
            /* 更新全局数据供屏幕显示 */
            g_temp_i = buf[2];
            g_temp_d = td;
            g_humi_i = buf[0];
            g_humi_d = buf[1];
            g_dht_ok = 1u;
            printf("Temp: %s%d.%d C   Humi: %d.%d %%RH\r\n",
                   neg ? "-" : " ", buf[2], td, buf[0], buf[1]);
        }
        else
        {
            g_dht_ok = 0u;
            if (ret == 1U) { printf("DHT11: no response (DATA=PE6, 4.7k pull-up)\r\n"); }
            else           { printf("DHT11: checksum error\r\n"); }
        }
        xSemaphoreGive(g_print_mutex);

        vTaskDelay(2000U / portTICK_PERIOD_MS);   /* 采样间隔 >= 2s */
    }
}

/* ================= 任务 6：GUI 显示 ================= */
/* 屏幕坐标（240 宽 x 320 高，扫描方向6，宽240高320）：
   注意 LCDConf 中 XSIZE=240, YSIZE=320。这里按横竖适配排版。 */
static void GUI_DrawPage(uint8_t page)
{
    char num[16];

    GUI_SetBkColor(GUI_BLACK);
    GUI_Clear();

    if (page == 0u)
    {
        /* 页0：个人信息 */
        GUI_SetColor(GUI_CYAN);
        GUI_DispCNString(24, 40, S_INFO, GUI_YELLOW);        /* 姓名：石景文 */
        GUI_DispCNString(24, 80, S_ID,   GUI_YELLOW);        /* 学号： */
        GUI_SetColor(GUI_WHITE);
        GUI_SetFont(GUI_FONT_16B_1);
        GUI_DispStringAt((const char *)S_IDNUM, 88, 80);      /* 249051191030 */
        GUI_DispCNString(24, 280, S_TIP, GUI_GRAY);          /* 按K1切换 */
    }
    else
    {
        /* 页1：温湿度 */
        GUI_DispCNString(40, 30, S_TITLE, GUI_CYAN);         /* 温湿度监测 */

        if (g_dht_ok)
        {
            GUI_DispCNString(24, 90, S_TEMP, GUI_YELLOW);    /* 温度： */
            sprintf(num, "%d.%d C", g_temp_i, g_temp_d);
            GUI_SetFont(GUI_FONT_16B_1);
            GUI_SetColor(GUI_WHITE);
            GUI_DispStringAt(num, 88, 90);

            GUI_DispCNString(24, 140, S_HUMI, GUI_YELLOW);   /* 湿度： */
            sprintf(num, "%d.%d %%", g_humi_i, g_humi_d);
            GUI_SetFont(GUI_FONT_16B_1);
            GUI_SetColor(GUI_WHITE);
            GUI_DispStringAt(num, 88, 140);
        }
        else
        {
            GUI_DispCNString(24, 120, S_TEMP, GUI_YELLOW);
        }
        GUI_DispCNString(24, 280, S_TIP, GUI_GRAY);          /* 按K1切换 */
    }
}

static void Task_GUI(void *pvParameters)
{
    uint8_t last_page = 0xFFu;
    uint8_t last_ok   = 0xFFu;
    uint8_t last_ti   = 0xFFu, last_td = 0xFFu, last_hi = 0xFFu, last_hd = 0xFFu;

    (void)pvParameters;

    /* ---- 诊断：确认 GUI 任务确实在运行、初始化走到哪一步 ---- */
    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
    printf("[GUI] task running, calling GUI_Init...\r\n");
    xSemaphoreGive(g_print_mutex);

    GUI_Init();                       /* 内部会调用 ILI9341_Init() 点亮背光 */

    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
    printf("[GUI] GUI_Init done. LCD ID = 0x%04X\r\n", lcdid);
    xSemaphoreGive(g_print_mutex);

    for (;;)
    {
        /* 页面切换或数据变化才重绘，避免闪烁 */
        if (g_page != last_page ||
            g_dht_ok != last_ok ||
            g_temp_i != last_ti || g_temp_d != last_td ||
            g_humi_i != last_hi || g_humi_d != last_hd)
        {
            last_page = g_page;
            last_ok   = g_dht_ok;
            last_ti   = g_temp_i; last_td = g_temp_d;
            last_hi   = g_humi_i; last_hd = g_humi_d;
            GUI_DrawPage(g_page);
        }
        GUI_Delay(100);
    }
}

/* ================= main ================= */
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

    /* ===== 上电 LCD 硬件自检：直接驱动 FSMC 填红屏 =====
       看到红屏 => 屏幕/FSMC/背光正常，问题只在 emWin 层；
       仍黑屏   => FSMC 接线或屏幕本身问题，与代码逻辑无关。 */
    ILI9341_Init();
    {
        uint32_t pix;
        ILI9341_Write_Cmd(0x2C);                 /* Write GRAM */
        for (pix = 0u; pix < (uint32_t)240u * 320u; pix++)
        {
            ILI9341_Write_Data(0xF800u);          /* RGB565 纯红 */
        }
    }
    printf("[INIT] LCD self-test RED fill done, ID=0x%04X\r\n", lcdid);

    printf("\r\n==== FreeRTOS + STemWin Ready ====\r\n");
    printf("LCD: ILI9341 240x320 (FSMC), GUI pages: info / temp-humi\r\n");
    printf("K1: switch screen, K2: beep SOS on/off, 115200-8-N-1\r\n");

    /* 创建内核资源 */
    g_uart_queue  = xQueueCreate(UART_QUEUE_LEN, sizeof(uint8_t));
    g_key1_sem    = xSemaphoreCreateBinary();
    g_key2_sem    = xSemaphoreCreateBinary();
    g_print_mutex = xSemaphoreCreateMutex();

    /* 创建六个任务（带返回值检查，便于定位创建失败） */
    printf("[INIT] Creating tasks...\r\n");
    if (xTaskCreate(Task_Rainbow,  "Rainbow", 128, NULL, 2, NULL) != pdPASS) printf("[INIT] Rainbow FAILED\r\n");
    if (xTaskCreate(Task_SOS,      "SOS",     128, NULL, 2, NULL) != pdPASS) printf("[INIT] SOS FAILED\r\n");
    if (xTaskCreate(Task_Key,      "KEY",     128, NULL, 3, NULL) != pdPASS) printf("[INIT] KEY FAILED\r\n");
    if (xTaskCreate(Task_UartEcho, "Echo",    128, NULL, 3, NULL) != pdPASS) printf("[INIT] Echo FAILED\r\n");
    if (xTaskCreate(Task_DHT11,    "DHT11",   256, NULL, 2, NULL) != pdPASS) printf("[INIT] DHT11 FAILED\r\n");
    if (xTaskCreate(Task_GUI,      "GUI",     2048, NULL, 2, NULL) != pdPASS) printf("[INIT] GUI FAILED\r\n");

    printf("[INIT] Starting scheduler...\r\n");
    vTaskStartScheduler();    /* 启动后不会返回 */

    for (;;) {}
}
