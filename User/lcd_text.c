/* ============================================================
 * lcd_text.c —— 裸机 FSMC 文字显示（不依赖 emWin）
 *
 * ILI9341 通过 FSMC Bank1 NE1 驱动，扫描方向 6（X=240, Y=320），
 * 与 main.c 开机红屏自检使用同一底层，已被硬件验证可用。
 * 中文点阵复用 FontChinese.c 的 cn_font（GBK 16x16），
 * ASCII 点阵来自 ascii_font.h（8x16）。
 * ============================================================ */
#include "stm32f10x.h"
#include "./lcd/bsp_ili9341_lcd_emwin.h"
#include "FontChinese.h"
#include "lcd_text.h"
#include "ascii_font.h"
#include "liya_image.h"

void LT_Init(void)
{
    ILI9341_Init();                 /* GPIO + FSMC + 复位 + 寄存器 + 扫描方向6 + 开背光 */
}

/* 设置 GRAM 地址窗口（扫描方向6 下逻辑坐标即物理坐标） */
static void LT_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    ILI9341_Write_Cmd(0x2Au);       /* CASET: 列地址 */
    ILI9341_Write_Data((uint16_t)(x0 >> 8));
    ILI9341_Write_Data((uint16_t)(x0 & 0xFF));
    ILI9341_Write_Data((uint16_t)(x1 >> 8));
    ILI9341_Write_Data((uint16_t)(x1 & 0xFF));

    ILI9341_Write_Cmd(0x2Bu);       /* RASET: 行地址 */
    ILI9341_Write_Data((uint16_t)(y0 >> 8));
    ILI9341_Write_Data((uint16_t)(y0 & 0xFF));
    ILI9341_Write_Data((uint16_t)(y1 >> 8));
    ILI9341_Write_Data((uint16_t)(y1 & 0xFF));

    ILI9341_Write_Cmd(0x2Cu);       /* RAMWR: 开始写 GRAM */
}

void LT_PutPixel(uint16_t x, uint16_t y, uint16_t color)
{
    LT_SetWindow(x, y, x, y);
    ILI9341_Write_Data(color);
}

void LT_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint32_t n = (uint32_t)w * h;
    LT_SetWindow(x, y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
    while (n--) { ILI9341_Write_Data(color); }
}

void LT_Clear(uint16_t color)
{
    LT_FillRect(0, 0, 240, 320, color);
}

/* 显示一个 8x16 ASCII 字符 */
void LT_PutASCII(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg)
{
    uint8_t c = (uint8_t)ch;
    const unsigned char *p;
    int row, col;
    if (c < 0x20 || c > 0x7E) c = '?';
    p = g_ascii_8x16[c - 0x20];
    for (row = 0; row < 16; row++)
    {
        uint8_t bits = p[row];
        LT_SetWindow((uint16_t)(x), (uint16_t)(y + row),
                     (uint16_t)(x + 7), (uint16_t)(y + row));
        for (col = 0; col < 8; col++)
        {
            ILI9341_Write_Data((bits & (1u << (7 - col))) ? color : bg);
        }
    }
}

/* 显示一个 16x16 GBK 汉字 */
void LT_PutCN(uint16_t x, uint16_t y, uint16_t gbk, uint16_t color, uint16_t bg)
{
    const uint16_t *bits = CN_GetBits(gbk);
    int row, col;
    if (bits == 0) { LT_FillRect(x, y, 16, 16, bg); return; }
    for (row = 0; row < 16; row++)
    {
        uint16_t rowbits = bits[row];
        LT_SetWindow((uint16_t)(x), (uint16_t)(y + row),
                     (uint16_t)(x + 15), (uint16_t)(y + row));
        for (col = 0; col < 16; col++)
        {
            ILI9341_Write_Data((rowbits & (1u << (15 - col))) ? color : bg);
        }
    }
}

/* GBK 混排字符串：汉字 16x16，ASCII 8x16 */
int LT_Puts(uint16_t x, uint16_t y, const unsigned char *s, uint16_t color, uint16_t bg)
{
    uint16_t cx = x;
    while (*s)
    {
        if (*s >= 0x80 && *(s + 1) != 0)
        {
            uint16_t code = (uint16_t)(((uint16_t)*s << 8) | *(s + 1));
            LT_PutCN(cx, y, code, color, bg);
            cx = (uint16_t)(cx + 16);
            s += 2;
        }
        else
        {
            LT_PutASCII(cx, y, (char)*s, color, bg);
            cx = (uint16_t)(cx + 8);
            s++;
        }
    }
    return (int)(cx - x);
}

/* 放大 ASCII 字符：scale=1/2/3，8x16 点阵等比例放大 */
void LT_PutBigASCII(uint16_t x, uint16_t y, char ch, uint8_t scale,
                    uint16_t color, uint16_t bg)
{
    uint8_t c = (uint8_t)ch;
    const unsigned char *p;
    int row, col, sr, sc;
    if (c < 0x20 || c > 0x7E) c = '?';
    if (scale < 1u) scale = 1u;
    p = g_ascii_8x16[c - 0x20];

    for (row = 0; row < 16; row++)
    {
        uint8_t bits = p[row];
        for (sr = 0; sr < scale; sr++)
        {
            LT_SetWindow(x, (uint16_t)(y + row * scale + sr),
                         (uint16_t)(x + 8u * scale - 1u),
                         (uint16_t)(y + row * scale + sr));
            for (col = 0; col < 8; col++)
            {
                uint16_t px = (bits & (1u << (7 - col))) ? color : bg;
                for (sc = 0; sc < scale; sc++) { ILI9341_Write_Data(px); }
            }
        }
    }
}

/* GBK 混排放大字符串：汉字仍用 16x16，ASCII 放大 */
int LT_PutsBig(uint16_t x, uint16_t y, const unsigned char *s, uint8_t scale,
               uint16_t color, uint16_t bg)
{
    uint16_t cx = x;
    while (*s)
    {
        if (*s >= 0x80 && *(s + 1) != 0)
        {
            uint16_t code = (uint16_t)(((uint16_t)*s << 8) | *(s + 1));
            LT_PutCN(cx, y, code, color, bg);
            cx = (uint16_t)(cx + 16u);
            s += 2;
        }
        else
        {
            LT_PutBigASCII(cx, y, (char)*s, scale, color, bg);
            cx = (uint16_t)(cx + 8u * scale);
            s++;
        }
    }
    return (int)(cx - x);
}

/* 圆角填充矩形：四角用逐行缩进模拟圆角 */
void LT_FillRoundRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      uint8_t r, uint16_t color)
{
    uint16_t i;
    if (w < 2u || h < 2u) return;
    if (r > w / 2u) r = (uint8_t)(w / 2u);
    if (r > h / 2u) r = (uint8_t)(h / 2u);

    /* 中间主体：上下留出圆角半径 */
    if (h > 2u * r) { LT_FillRect(x, (uint16_t)(y + r), w, (uint16_t)(h - 2u * r), color); }
    if (w > 2u * r) { LT_FillRect((uint16_t)(x + r), y, (uint16_t)(w - 2u * r), h, color); }

    /* 四个圆角：每行按圆弧缩进 */
    for (i = 0; i < r; i++)
    {
        uint16_t d = (uint16_t)(r - i);
        uint16_t inset = (uint16_t)(r - 1u - (uint16_t)((d * d) / (2u * r)));
        uint16_t rw = (uint16_t)(w - 2u * inset);
        uint16_t rh = (uint16_t)(h - 2u * inset);
        if (inset < r && rw > 0u && rh > 0u)
        {
            LT_SetWindow((uint16_t)(x + inset), (uint16_t)(y + i),
                         (uint16_t)(x + inset + rw - 1u), (uint16_t)(y + i));
            { uint32_t n = rw; while (n--) { ILI9341_Write_Data(color); } }
            LT_SetWindow((uint16_t)(x + inset), (uint16_t)(y + h - 1u - i),
                         (uint16_t)(x + inset + rw - 1u), (uint16_t)(y + h - 1u - i));
            { uint32_t n = rw; while (n--) { ILI9341_Write_Data(color); } }
        }
    }
}

/* 通用图片绘制：把 iw x ih 的图像缩放到 w x h 显示（最近邻） */
void LT_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                  const uint16_t *img, uint16_t iw, uint16_t ih)
{
    uint16_t row, col;
    if (img == 0 || w == 0u || h == 0u || iw == 0u || ih == 0u) return;
    for (row = 0; row < h; row++)
    {
        uint16_t sy = (uint16_t)(((uint32_t)row * ih) / h);
        LT_SetWindow(x, (uint16_t)(y + row), (uint16_t)(x + w - 1u),
                     (uint16_t)(y + row));
        for (col = 0; col < w; col++)
        {
            uint16_t sx = (uint16_t)(((uint32_t)col * iw) / w);
            ILI9341_Write_Data(img[(uint32_t)sy * iw + sx]);
        }
    }
}

/* 莉雅素材：带鎏金边框的角色卡片 */
void LT_DrawLiya(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    LT_FillRoundRect((uint16_t)(x - 2u), (uint16_t)(y - 2u),
                     (uint16_t)(w + 4u), (uint16_t)(h + 4u), 6u, LT_GOLD);
    LT_DrawImage(x, y, w, h, g_liya_img, LIYA_W, LIYA_H);
}
