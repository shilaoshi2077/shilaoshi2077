/* 触摸层桩函数：本工程用 K1/K2 按键操作，不使用触摸屏。
   emWin 库（GUI_SUPPORT_TOUCH=1）会引用以下 4 个函数，这里提供空实现，
   使链接通过且不占用 XPT2046/FSMC 以外的外设。 */
#include "GUI.h"

void GUI_TOUCH_X_ActivateX(void) {}
void GUI_TOUCH_X_ActivateY(void) {}

int GUI_TOUCH_X_MeasureX(void)
{
    return 0;   /* 无触摸：返回 0，GUI 认为无按下 */
}

int GUI_TOUCH_X_MeasureY(void)
{
    return 0;
}
