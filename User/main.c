/**
 * 蜂鸣器 SOS —— 主程序（只做初始化和调度，具体实现见各模块）
 *
 *   bsp_beep.c/h : 蜂鸣器 PA8 驱动
 *   bsp_delay.c/h: SysTick 毫秒延时
 *   bsp_sos.c/h  : 摩尔斯 SOS 时序
 */
#include "bsp_beep.h"
#include "bsp_sos.h"

int main(void)
{
    BEEP_Init();

    while (1)
    {
        SOS_Send();
    }
}
