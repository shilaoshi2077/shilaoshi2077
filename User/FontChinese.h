#ifndef FONTCHINESE_H
#define FONTCHINESE_H

#include <stdint.h>
#include "GUI.h"

void GUI_DrawCNChar(int x0, int y0, uint16_t code, unsigned int color);
int  GUI_DispCNString(int x0, int y0, const unsigned char *s, unsigned int color);

/* 裸机显示用：按 GBK 码返回 16x16 点阵首地址（找不到返回 NULL） */
const uint16_t *CN_GetBits(uint16_t code);

#endif /* FONTCHINESE_H */
