#include "stm32f10x.h"

#define BEEP_ON()   (GPIOA->BSRR = GPIO_BSRR_BS8)
#define BEEP_OFF()  (GPIOA->BSRR = GPIO_BSRR_BR8)

static void delay_ms(uint32_t ms)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = 0x00000005U;
    while (ms > 0U)
    {
        while ((SysTick->CTRL & 0x00010000U) == 0U)
        {
        }
        ms--;
    }
    SysTick->CTRL = 0U;
}

static void beep_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    GPIOA->CRH = (GPIOA->CRH & ~0x0000000FU) | 0x00000003U;
    BEEP_OFF();
}

// ?? ·
static void beep_dot(void)
{
    BEEP_ON();
    delay_ms(200);
    BEEP_OFF();
    delay_ms(200);
}
// ?? —
static void beep_dash(void)
{
    BEEP_ON();
    delay_ms(600);
    BEEP_OFF();
    delay_ms(200);
}

static void beep_sos(void)
{
    // S ???
    beep_dot();
    beep_dot();
    beep_dot();
    delay_ms(600);

    // O ???
    beep_dash();
    beep_dash();
    beep_dash();
    delay_ms(600);

    // S ???
    beep_dot();
    beep_dot();
    beep_dot();
    delay_ms(1000); // ?? SOS ??,???
}

int main(void)
{
    beep_init();
    while(1)
    {
        beep_sos();
    }
}
