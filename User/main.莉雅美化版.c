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
#include "lcd_text.h"
#include "xpt2046.h"
#include "mpu6050.h"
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
static const unsigned char S_STEPS[]  = "\xB2\xBD\xCA\xFD";                                 /* 步数 */
static const unsigned char S_STEP_T[] = "\xD2\xCB\xB6\xAF\xBC\xC6\xB2\xBD";                 /* 晃动计步 */
static const unsigned char S_BACK[]   = "\xB7\xB5\xBB\xD8";                                 /* 返回 */
static const unsigned char S_TIMES[]  = "\xB4\xCE";                                         /* 次 */
static const unsigned char S_BAND[]   = "\xD4\xCB\xB6\xAF\xCA\xD6\xBB\xB7";                 /* 运动手环 */
static const unsigned char S_TEMP_T[] = "\xCE\xC2\xCA\xAA\xB6\xC8";                         /* 温湿度 */
static const unsigned char S_TIP2[]   = "\xB0\xB4\x4B\x31\xC7\xD0\xBB\xBB\x20\x4B\x32\xB7\xE4\xC3\xF9\xC6\xF7"; /* 按K1切换 K2蜂鸣器 */
static const unsigned char S_LIYA[]   = "\xC0\xF2\xD1\xC5\x20\x53\x54\x45\x50";             /* 莉雅 STEP */

/* ---------- 屏幕按钮区域（240x320，扫描方向6）----------
   顶部标题栏右侧「步数/返回」按钮，点击切页 */
#define BTN_X      168u
#define BTN_Y       5u
#define BTN_W       64u
#define BTN_H       24u
#define IN_BTN(x,y) (((x) >= BTN_X) && ((x) <= (BTN_X + BTN_W)) && \
                     ((y) >= BTN_Y) && ((y) <= (BTN_Y + BTN_H)))

/* ---------- 全局句柄/状态 ---------- */
static QueueHandle_t      g_uart_queue;
static SemaphoreHandle_t  g_key1_sem;
static SemaphoreHandle_t  g_key2_sem;
static SemaphoreHandle_t  g_print_mutex;

static volatile uint8_t   g_page      = 0u; /* 屏幕页面：0=个人信息 1=温湿度 2=步数 */
static volatile uint8_t   g_sos_on    = 0u; /* SOS 蜂鸣器开关，K2 翻转 */
static volatile uint32_t  g_steps     = 0u; /* 计步数（MPU6050） */
static volatile uint8_t   g_mpu_ok    = 0u; /* MPU6050 是否检测成功 */

/* 触摸/校准控制 */
static volatile uint8_t   g_calib_req   = 0u; /* 串口收到 'c' 置 1，请求校准 */
static volatile uint8_t   g_calibrating = 0u; /* 校准中：GUI 暂停重绘，避免覆盖十字 */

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
                g_page = (uint8_t)(g_page + 1U) % 3U;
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
            /* 'c'/'C' 作为触摸校准命令，不回显 */
            if (ch == (uint8_t)'c' || ch == (uint8_t)'C')
            {
                g_calib_req = 1u;
                continue;
            }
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

/* ================= 任务 6：屏幕显示（裸机 FSMC，不依赖 emWin） ================= */
/* 屏幕坐标（240 宽 x 320 高，扫描方向6）。逐字节点阵绘制，稳定可靠。 */
/* ---------- 统一界面框架：鎏金标题栏 + 页码点 + 底部导航 ---------- */
static void Draw_Header(uint8_t page)
{
    const unsigned char *title;
    uint8_t i;

    LT_FillRect(0, 0, 240u, 34u, LT_FOREST);
    LT_FillRect(0, 34u, 240u, 2u, LT_GOLD);

    if (page == 0u)      { title = S_BAND; }
    else if (page == 1u) { title = S_TEMP_T; }
    else                 { title = S_STEPS; }
    LT_Puts(10u, 9u, title, LT_LGOLD, LT_FOREST);

    /* 三页指示点：当前页亮金，其余暗灰 */
    for (i = 0u; i < 3u; i++)
    {
        LT_FillRect((uint16_t)(90u + i * 10u), 15u, 5u, 5u,
                    (i == page) ? LT_LGOLD : LT_GRAY);
    }
}

static void Draw_Footer(void)
{
    LT_FillRect(0, 293u, 240u, 2u, LT_GOLD);
    LT_FillRect(0, 295u, 240u, 25u, LT_FOREST);
    LT_Puts(8u, 301u, S_TIP2, LT_SILVER, LT_FOREST);
}

/* 鎏金圆角按钮：步数页显示「返回」，其余页显示「步数」 */
static void Draw_Button(uint8_t page_for_btn)
{
    const unsigned char *label = (page_for_btn == 2u) ? S_BACK : S_STEPS;

    LT_FillRoundRect(BTN_X, BTN_Y, BTN_W, BTN_H, 5u, LT_GOLD);
    LT_FillRoundRect((uint16_t)(BTN_X + 1u), (uint16_t)(BTN_Y + 1u),
                     (uint16_t)(BTN_W - 2u), (uint16_t)(BTN_H - 2u), 4u, LT_FOREST);
    LT_Puts((uint16_t)(BTN_X + 16u), (uint16_t)(BTN_Y + 4u), label, LT_LGOLD, LT_FOREST);
}

/* ---------- 页0：运动手环主页（莉雅主视觉 + 个人信息卡） ---------- */
static void Draw_PageInfo(void)
{
    LT_DrawLiya(40u, 50u, 160u, 110u);
    LT_Puts(84u, 165u, S_LIYA, LT_OLIVE, LT_DARK);           /* 莉雅 STEP */

    /* 鎏金描边的个人信息卡 */
    LT_FillRoundRect(16u, 186u, 208u, 96u, 8u, LT_GOLD);
    LT_FillRoundRect(18u, 188u, 204u, 92u, 7u, LT_PANEL);
    LT_Puts(30u, 200u, S_INFO, LT_LGOLD, LT_PANEL);          /* 姓名：石景文 */
    LT_Puts(30u, 234u, S_ID,  LT_LGOLD, LT_PANEL);           /* 学号： */
    LT_Puts(78u, 234u, S_IDNUM, LT_WHITE, LT_PANEL);         /* 249051191030 */
}

/* ---------- 页1：温湿度（莉雅小像 + 两张数据卡） ---------- */
static void Draw_PageEnv(char *num)
{
    LT_DrawLiya(12u, 50u, 80u, 55u);
    LT_Puts(100u, 60u, S_TITLE, LT_LGOLD, LT_DARK);          /* 温湿度监测 */

    /* 温度卡 */
    LT_FillRoundRect(16u, 118u, 208u, 74u, 8u, LT_GOLD);
    LT_FillRoundRect(18u, 120u, 204u, 70u, 7u, LT_PANEL);
    LT_Puts(30u, 128u, S_TEMP, LT_LGOLD, LT_PANEL);          /* 温度： */
    if (g_dht_ok)
    {
        sprintf(num, "%d.%dC", g_temp_i, g_temp_d);
        LT_PutsBig(30u, 150u, (const unsigned char *)num, 2u, LT_WHITE, LT_PANEL);
    }
    else
    {
        LT_Puts(30u, 150u, (const unsigned char *)"wait...", LT_GRAY, LT_PANEL);
    }

    /* 湿度卡 */
    LT_FillRoundRect(16u, 200u, 208u, 74u, 8u, LT_GOLD);
    LT_FillRoundRect(18u, 202u, 204u, 70u, 7u, LT_PANEL);
    LT_Puts(30u, 210u, S_HUMI, LT_LGOLD, LT_PANEL);          /* 湿度： */
    if (g_dht_ok)
    {
        sprintf(num, "%d.%d%%", g_humi_i, g_humi_d);
        LT_PutsBig(30u, 232u, (const unsigned char *)num, 2u, LT_CYAN, LT_PANEL);
    }
}

/* ---------- 页2：计步（莉雅小像 + 大号步数） ---------- */
static void Draw_PageStep(char *num)
{
    int w;

    LT_DrawLiya(12u, 50u, 80u, 55u);
    LT_Puts(100u, 60u, S_STEP_T, LT_LGOLD, LT_DARK);         /* 晃动计步 */

    LT_FillRoundRect(16u, 118u, 208u, 158u, 8u, LT_GOLD);
    LT_FillRoundRect(18u, 120u, 204u, 154u, 7u, LT_PANEL);
    LT_Puts(30u, 130u, S_STEPS, LT_LGOLD, LT_PANEL);         /* 步数 */

    sprintf(num, "%lu", (unsigned long)g_steps);
    w = LT_PutsBig(30u, 160u, (const unsigned char *)num, 3u, LT_LGOLD, LT_PANEL);
    LT_Puts((uint16_t)(30u + w + 4u), 176u, S_TIMES, LT_SILVER, LT_PANEL);  /* 次 */

    if (!g_mpu_ok)
    {
        LT_Puts(30u, 236u, (const unsigned char *)"MPU6050 ?", LT_RED, LT_PANEL);
    }
}

static void GUI_DrawPage(uint8_t page)
{
    char num[16];

    LT_Clear(LT_DARK);
    Draw_Header(page);

    if (page == 0u)      { Draw_PageInfo(); }
    else if (page == 1u) { Draw_PageEnv(num); }
    else                 { Draw_PageStep(num); }

    Draw_Footer();
    Draw_Button(page);
}

static void Task_GUI(void *pvParameters)
{
    uint8_t  last_page = 0xFFu;
    uint8_t  last_ok   = 0xFFu;
    uint8_t  last_ti   = 0xFFu, last_td = 0xFFu, last_hi = 0xFFu, last_hd = 0xFFu;
    uint32_t last_steps = 0xFFFFFFFFu;

    (void)pvParameters;

    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
    printf("[GUI] bare-metal LCD task running\r\n");
    xSemaphoreGive(g_print_mutex);

    for (;;)
    {
        /* 校准期间暂停重绘，避免覆盖屏幕上的校准十字 */
        if (g_calibrating != 0u)
        {
            vTaskDelay(100 / portTICK_PERIOD_MS);
            continue;
        }

        /* 页面切换或数据变化才重绘，避免闪烁 */
        if (g_page != last_page ||
            g_dht_ok != last_ok ||
            g_temp_i != last_ti || g_temp_d != last_td ||
            g_humi_i != last_hi || g_humi_d != last_hd ||
            g_steps != last_steps)
        {
            last_page  = g_page;
            last_ok    = g_dht_ok;
            last_ti    = g_temp_i; last_td = g_temp_d;
            last_hi    = g_humi_i; last_hd = g_humi_d;
            last_steps = g_steps;
            GUI_DrawPage(g_page);
        }
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

/* ================= 触摸校准：画十字回调 ================= */
static void Touch_DrawCross(uint16_t x, uint16_t y)
{
    char msg[32];
    LT_Clear(LT_FOREST);
    LT_FillRect(0, 34u, 240u, 2u, LT_GOLD);
    /* 横竖各画一条 21 像素的十字线（鎏金） */
    LT_FillRect((uint16_t)(x - 10u), y, 21u, 1u, LT_LGOLD);
    LT_FillRect(x, (uint16_t)(y - 10u), 1u, 21u, LT_LGOLD);
    /* 顶部提示 */
    sprintf(msg, "Tap the cross to calibrate");
    LT_Puts(10, 10, (const unsigned char *)msg, LT_OLIVE, LT_FOREST);
}

/* ================= 任务 7：触摸屏 ================= */
/* 点击屏幕上半部 = 切页；下半部 = 蜂鸣器 SOS；
   与 K1/K2 按键功能共存。串口发 'c' 进入触摸校准。 */
static void Task_Touch(void *pvParameters)
{
    uint16_t tx, ty;
    (void)pvParameters;

    vTaskDelay(500U / portTICK_PERIOD_MS);   /* 等待系统稳定 */

    for (;;)
    {
        /* 处理校准请求 */
        if (g_calib_req != 0u)
        {
            g_calib_req = 0u;
            g_calibrating = 1u;              /* 暂停 GUI 重绘 */
            vTaskDelay(300U / portTICK_PERIOD_MS);

            XPT2046_RunCalibration(Touch_DrawCross);

            g_calibrating = 0u;
            LT_Clear(LT_BLACK);              /* 校准结束，恢复黑屏，GUI 会重绘 */
            printf("[TOUCH] calibration done, back to normal.\r\n");
            continue;
        }

        /* 触摸检测：只在按下瞬间处理一次 */
        if (XPT2046_TouchDetect() == TOUCH_PRESSED)
        {
            if (XPT2046_GetPoint(&tx, &ty) != 0u)
            {
                xSemaphoreTake(g_print_mutex, portMAX_DELAY);
                printf("[TOUCH] x=%d y=%d\r\n", tx, ty);

                /* 优先判断屏幕按钮区域 */
                if (IN_BTN(tx, ty))
                {
                    if (g_page == 2u)
                    {
                        g_page = 0u;                        /* 步数页：返回个人信息页 */
                        printf("[TOUCH] BACK button -> page 0\r\n");
                    }
                    else
                    {
                        g_page = 2u;                        /* 其他页：切到步数页 */
                        printf("[TOUCH] STEPS button -> page 2\r\n");
                    }
                }
                else if (ty < 160u)
                {
                    /* 上半屏：切换页面（3 页循环） */
                    g_page = (uint8_t)(g_page + 1U) % 3U;
                    printf("[TOUCH] upper half -> page %d\r\n", g_page);
                }
                else
                {
                    /* 下半屏：蜂鸣器 SOS 开关 */
                    g_sos_on = (uint8_t)!g_sos_on;
                    if (!g_sos_on) { BEEP_Off(); }
                    printf("[TOUCH] lower half -> BEEP SOS %s\r\n", g_sos_on ? "ON" : "OFF");
                }
                xSemaphoreGive(g_print_mutex);
            }
        }
        vTaskDelay(5U / portTICK_PERIOD_MS);
    }
}

/* ================= 任务 8：MPU6050 计步 ================= */
/* 每 20ms 采样一次加速度，状态机保证"晃一下只加一步" */
static void Task_Step(void *pvParameters)
{
    (void)pvParameters;

    vTaskDelay(300U / portTICK_PERIOD_MS);   /* 等待 MPU 上电稳定 */

    if (MPU6050_Init() != 0u)
    {
        g_mpu_ok = 1u;
        printf("[STEP] MPU6050 detected (ID=0x%02X), ready.\r\n", MPU6050_WhoAmI());
    }
    else
    {
        printf("[STEP] MPU6050 NOT detected! Check PB6/SCL PB7/SDA wiring.\r\n");
    }

    for (;;)
    {
        if (g_mpu_ok && MPU6050_StepTick())
        {
            g_steps++;
            xSemaphoreTake(g_print_mutex, portMAX_DELAY);
            printf("[STEP] step count = %lu\r\n", (unsigned long)g_steps);
            xSemaphoreGive(g_print_mutex);
        }
        vTaskDelay(20U / portTICK_PERIOD_MS);   /* 20ms 采样周期 */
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
    XPT2046_Init();                              /* 触摸屏：PE4/PD13/PE0/PE2/PE3 */

    /* ===== 初始化 LCD（裸机 FSMC 显示，不依赖 emWin） ===== */
    LT_Init();
    LT_Clear(LT_FOREST);                         /* 开机主题 splash，确认 LCD 已就绪 */
    LT_DrawLiya(40u, 60u, 160u, 110u);
    LT_Puts(48u, 190u, S_BAND, LT_LGOLD, LT_FOREST);
    printf("[INIT] LCD init done (bare-metal), ID=0x%04X\r\n", lcdid);

    printf("\r\n==== FreeRTOS + STemWin + TOUCH + IMU Ready ====\r\n");
    printf("LCD: ILI9341 240x320 (FSMC), pages: info / temp-humi / steps\r\n");
    printf("K1: switch page, K2: beep SOS, 115200-8-N-1\r\n");
    printf("TOUCH: top button = STEPS/BACK, upper half = page, lower half = beep SOS\r\n");
    printf("STEP: shake MPU6050 (PB6/PB7) once = +1 step\r\n");
    if (XPT2046_IsCalibrated() == 0u)
    {
        printf("[TOUCH] Using default parameters (ready to use).\r\n");
    }
    else
    {
        printf("[TOUCH] calibration loaded from Flash.\r\n");
    }
    printf("[TOUCH] Tap upper half = switch page, lower half = beep SOS.\r\n");
    printf("[TOUCH] Send 'c' to recalibrate if touch is inaccurate.\r\n");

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
    if (xTaskCreate(Task_Touch,    "TOUCH",  1024, NULL, 3, NULL) != pdPASS) printf("[INIT] TOUCH FAILED\r\n");
    if (xTaskCreate(Task_Step,     "STEP",    256, NULL, 2, NULL) != pdPASS) printf("[INIT] STEP FAILED\r\n");

    printf("[INIT] Starting scheduler...\r\n");
    vTaskStartScheduler();    /* 启动后不会返回 */

    for (;;) {}
}
