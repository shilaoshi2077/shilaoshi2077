#ifndef __BSP_BEEP_H
#define __BSP_BEEP_H

#include "stm32f10x.h"

/* 蜂鸣器驱动层：只负责 PA8 电平，不含任何业务逻辑 */
void BEEP_Init(void);
void BEEP_On(void);
void BEEP_Off(void);

#endif /* __BSP_BEEP_H */
