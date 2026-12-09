#include "bsp_delay.h"

/*
 * SysTick 轮询延时（系统时钟 72MHz）：
 * 不启用中断、不占用 SysTick_Handler，工程原有的中断文件不受影响。
 */
void Delay_ms(uint32_t ms)
{
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms-- > 0U)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }
    SysTick->CTRL = 0U;
}
