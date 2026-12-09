#ifndef __BSP_SOS_H
#define __BSP_SOS_H

#include "stm32f10x.h"

/* 业务层：摩尔斯电码 SOS */
#define SOS_UNIT_MS   200U      /* 1 个时间单位 = 200ms，改这里即可调整节奏 */

void SOS_Send(void);            /* 发送一轮 "SOS"，含组间停顿 */

#endif /* __BSP_SOS_H */
