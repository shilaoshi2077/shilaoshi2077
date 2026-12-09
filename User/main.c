#include "stm32f10x.h"
#include "bsp_rgb.h"

static volatile uint32_t s_tick_ms = 0;

/* 用 TIM2 做 1ms 时基，不占用 SysTick（工程里的 delay 仍可正常使用） */
static void Rainbow_TimeBaseInit(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructure.TIM_Period = 1000 - 1;       /* 1ms */
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;      /* 72MHz / 72 = 1MHz */
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM2, ENABLE);
}

void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        s_tick_ms++;
    }
}

/* HSV 色相环转 RGB：S=1, V=1，色相 hue 范围 0~359 */
static void HSV_To_RGB(uint16_t hue, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t sector = (uint8_t)(hue / 60);
    uint8_t pos = (uint8_t)(hue % 60);
    uint8_t up = (uint8_t)((uint32_t)pos * 255u / 60u);
    uint8_t down = (uint8_t)(255u - up);

    switch (sector) {
        case 0:  *r = 255; *g = up;   *b = 0;   break;
        case 1:  *r = down;*g = 255;  *b = 0;   break;
        case 2:  *r = 0;   *g = 255;  *b = up;  break;
        case 3:  *r = 0;   *g = down; *b = 255; break;
        case 4:  *r = up;  *g = 0;    *b = 255; break;
        default: *r = 255; *g = 0;    *b = down;break;
    }
}

int main(void)
{
    uint16_t hue = 0;
    uint32_t last_tick = 0;
    uint8_t r, g, b;

    RGB_Init();
    Rainbow_TimeBaseInit();

    while (1) {
        /* 每 10ms 前进 1 度色相，360 度约 3.6 秒一圈 */
        if ((uint32_t)(s_tick_ms - last_tick) >= 10u) {
            last_tick = s_tick_ms;
            hue = (hue + 1) % 360;
            HSV_To_RGB(hue, &r, &g, &b);
            RGB_SetColor(r, g, b);
        }
    }
}
