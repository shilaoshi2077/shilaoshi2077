#include "bsp_sos.h"
#include "bsp_beep.h"
#include "bsp_delay.h"

/*
 * 标准摩尔斯时序：
 *   点 = 1 单位，划 = 3 单位，符号间隔 = 1 单位
 *   字母间隔 = 3 单位，每轮 SOS 之间 = 7 单位
 *   S = · · ·    O = — — —    S = · · ·
 */

/* 点：响 1 单位 */
static void Morse_Dot(void)
{
    BEEP_On();
    Delay_ms(SOS_UNIT_MS);
    BEEP_Off();
}

/* 划：响 3 单位 */
static void Morse_Dash(void)
{
    BEEP_On();
    Delay_ms(3U * SOS_UNIT_MS);
    BEEP_Off();
}

/* 静音若干单位 */
static void Morse_Gap(uint8_t units)
{
    Delay_ms((uint32_t)units * SOS_UNIT_MS);
}

/* S = · · · */
static void Morse_S(void)
{
    Morse_Dot();  Morse_Gap(1);
    Morse_Dot();  Morse_Gap(1);
    Morse_Dot();
}

/* O = — — — */
static void Morse_O(void)
{
    Morse_Dash(); Morse_Gap(1);
    Morse_Dash(); Morse_Gap(1);
    Morse_Dash();
}

void SOS_Send(void)
{
    Morse_S();  Morse_Gap(3);   /* S 与 O 之间 */
    Morse_O();  Morse_Gap(3);   /* O 与 S 之间 */
    Morse_S();  Morse_Gap(7);   /* 一轮结束后停顿，再重复 */
}
