#ifndef __LCD_TEXT_H
#define __LCD_TEXT_H

#include <stdint.h>

/* 裸机 FSMC 显示：不依赖 emWin，直接写 ILI9341 GRAM */
void LT_Init(void);                                   /* 初始化 LCD（含背光） */
void LT_Clear(uint16_t color);                        /* 全屏填充 RGB565 */
void LT_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void LT_PutPixel(uint16_t x, uint16_t y, uint16_t color);

void LT_PutASCII(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg);
void LT_PutCN(uint16_t x, uint16_t y, uint16_t gbk, uint16_t color, uint16_t bg);
int  LT_Puts(uint16_t x, uint16_t y, const unsigned char *s, uint16_t color, uint16_t bg);

/* 美化扩展：放大 ASCII、圆角卡片、图片 */
void LT_PutBigASCII(uint16_t x, uint16_t y, char ch, uint8_t scale, uint16_t color, uint16_t bg);
int  LT_PutsBig(uint16_t x, uint16_t y, const unsigned char *s, uint8_t scale,
                uint16_t color, uint16_t bg);
void LT_FillRoundRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      uint8_t r, uint16_t color);
void LT_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                  const uint16_t *img, uint16_t iw, uint16_t ih);
void LT_DrawLiya(uint16_t x, uint16_t y, uint16_t w, uint16_t h); /* 莉雅素材 */

/* 常用 RGB565 颜色 */
#define LT_BLACK   0x0000u
#define LT_WHITE   0xFFFFu
#define LT_RED     0xF800u
#define LT_GREEN   0x07E0u
#define LT_BLUE    0x001Fu
#define LT_YELLOW  0xFFE0u
#define LT_CYAN    0x07FFu
#define LT_GRAY    0x8410u

/* 运动手环主题色（莉雅配色：森林绿 + 鎏金） */
#define LT_DARK    0x0000u   /* 深黑底 */
#define LT_PANEL   0x1123u   /* 深灰绿卡片 */
#define LT_FOREST  0x09C5u   /* 森林绿标题栏 */
#define LT_OLIVE   0x6C64u   /* 莉雅橄榄绿 */
#define LT_GOLD    0xCD04u   /* 暗金 */
#define LT_LGOLD   0xFFE0u   /* 亮金 */
#define LT_SILVER  0xB5D6u   /* 浅银灰 */

#endif /* __LCD_TEXT_H */
