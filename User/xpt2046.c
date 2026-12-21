#include "xpt2046.h"
#include "stm32f10x_flash.h"
#include <stdio.h>
#include <string.h>

/* ============================================================
 * XPT2046 电阻触摸屏驱动（适配裸机工程，校准参数存内部 Flash）
 * ============================================================ */

/* 当前校准参数（全局，上电从 Flash 载入） */
static XPT_Para  g_para;
static uint8_t   g_para_valid = 0u;

/* 默认系数（野火指南者扫描方式6典型值，未校准时的兜底） */
static const XPT_Para g_para_default = {
    -0.001848f,  0.066984f, -12.807136f,
    -0.084858f, -0.000805f, 333.395386f
};

/* ---------- 微秒级延时（不依赖 SysTick，FreeRTOS 下可用） ---------- */
static void XPT_DelayUS(volatile uint32_t n)
{
    while (n--)
    {
        volatile uint8_t x = 12;
        while (x--) {}
    }
}

/* ---------- 初始化 GPIO ---------- */
void XPT2046_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(XPT2046_SPI_GPIO_CLK | XPT2046_PENIRQ_GPIO_CLK, ENABLE);

    /* CLK / MOSI / CS：推挽输出 */
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_10MHz;

    gpio.GPIO_Pin = XPT2046_SPI_CLK_PIN;
    GPIO_Init(XPT2046_SPI_CLK_PORT, &gpio);
    gpio.GPIO_Pin = XPT2046_SPI_MOSI_PIN;
    GPIO_Init(XPT2046_SPI_MOSI_PORT, &gpio);
    gpio.GPIO_Pin = XPT2046_SPI_CS_PIN;
    GPIO_Init(XPT2046_SPI_CS_PORT, &gpio);

    /* MISO：上拉输入 */
    gpio.GPIO_Pin  = XPT2046_SPI_MISO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(XPT2046_SPI_MISO_PORT, &gpio);

    /* PENIRQ：上拉输入（触摸时 PE4 被拉低） */
    gpio.GPIO_Pin  = XPT2046_PENIRQ_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(XPT2046_PENIRQ_GPIO_PORT, &gpio);

    XPT2046_CS_DISABLE();       /* 先不选中 */

    /* 上电先尝试从 Flash 读参数，失败则用野火默认参数
       注意：默认参数直接置为有效，触摸上电即可用；用户后续可发 'c' 重新校准 */
    if (XPT2046_LoadPara() == 0u)
    {
        g_para = g_para_default;
        g_para_valid = 1u;   /* 改为有效：避免未校准时触摸完全失效 */
    }
}

/* 回退到野火默认参数（校准失败时调用，保证触摸仍可用） */
static void XPT_FallbackDefault(void)
{
    g_para = g_para_default;
    g_para_valid = 1u;
}

/* ---------- 软件 SPI：发送 8 位命令 ---------- */
static void XPT_WriteCMD(uint8_t cmd)
{
    uint8_t i;
    XPT2046_MOSI_0();
    XPT2046_CLK_LOW();
    for (i = 0u; i < 8u; i++)
    {
        if ((cmd >> (7u - i)) & 0x01u) { XPT2046_MOSI_1(); }
        else                           { XPT2046_MOSI_0(); }
        XPT_DelayUS(2);
        XPT2046_CLK_HIGH();
        XPT_DelayUS(2);
        XPT2046_CLK_LOW();
    }
}

/* ---------- 软件 SPI：读取 12 位转换结果 ---------- */
static uint16_t XPT_ReadCMD(void)
{
    uint8_t  i;
    uint16_t buf = 0u;
    XPT2046_MOSI_0();
    XPT2046_CLK_HIGH();
    for (i = 0u; i < 12u; i++)
    {
        XPT2046_CLK_LOW();
        buf |= (uint16_t)XPT2046_MISO() << (11u - i);
        XPT2046_CLK_HIGH();
    }
    return buf;
}

/* ---------- 读单个通道 AD ---------- */
static uint16_t XPT_ReadAdc(uint8_t channel)
{
    uint16_t v;
    XPT2046_CS_ENABLE();
    XPT_WriteCMD(channel);
    v = XPT_ReadCMD();
    XPT2046_CS_DISABLE();
    return v;
}

/* ---------- 中值滤波读 X/Y 原始 AD（采 10 次去极值求平均） ---------- */
uint8_t XPT2046_ReadRaw(int16_t *adx, int16_t *ady)
{
    uint8_t  cnt = 0u, i, j;
    int16_t  bx[10], by[10];
    int16_t  tmp;
    int32_t  sx = 0, sy = 0;

    /* 固定采样 10 次，不依赖 PENIRQ 持续时间（轻点也能采满） */
    for (cnt = 0u; cnt < 10u; cnt++)
    {
        bx[cnt] = (int16_t)XPT_ReadAdc(XPT2046_CHANNEL_X);
        by[cnt] = (int16_t)XPT_ReadAdc(XPT2046_CHANNEL_Y);
    }
    cnt = 10u;

    /* 冒泡排序（小 -> 大） */
    for (i = 0u; i < cnt; i++)
    {
        for (j = i + 1u; j < cnt; j++)
        {
            if (bx[i] > bx[j]) { tmp = bx[i]; bx[i] = bx[j]; bx[j] = tmp; }
            if (by[i] > by[j]) { tmp = by[i]; by[i] = by[j]; by[j] = tmp; }
        }
    }
    /* 掐头去尾求平均 */
    for (i = 1u; i < (cnt - 1u); i++)
    {
        sx += bx[i];
        sy += by[i];
    }
    *adx = (int16_t)(sx / (cnt - 2u));
    *ady = (int16_t)(sy / (cnt - 2u));
    return 1u;
}

/* ---------- 触摸检测状态机（消抖） ---------- */
uint8_t XPT2046_TouchDetect(void)
{
    typedef enum { ST_RELEASE = 0, ST_WAITING, ST_PRESSED } TouchState;
    static TouchState state = ST_RELEASE;
    static uint8_t debounce = 0u;
    uint8_t ret = TOUCH_NOT_PRESSED;

    switch (state)
    {
        case ST_RELEASE:
            if (XPT2046_PENIRQ_Read() == XPT2046_PENIRQ_ActiveLevel)
            {
                state = ST_WAITING;
            }
            break;
        case ST_WAITING:
            if (XPT2046_PENIRQ_Read() == XPT2046_PENIRQ_ActiveLevel)
            {
                if (++debounce >= 3u)   /* 3 次检测约 15ms 消抖 */
                {
                    debounce = 0u;
                    state = ST_PRESSED;
                    ret = TOUCH_PRESSED;   /* 只在按下瞬间返回一次 */
                }
            }
            else
            {
                debounce = 0u;
                state = ST_RELEASE;
            }
            break;
        case ST_PRESSED:
            if (XPT2046_PENIRQ_Read() != XPT2046_PENIRQ_ActiveLevel)
            {
                state = ST_RELEASE;        /* 等待松手后才允许下一次按下 */
            }
            break;
        default:
            state = ST_RELEASE;
            break;
    }
    return ret;
}

/* ---------- 读校准后的屏幕坐标 ---------- */
uint8_t XPT2046_GetPoint(uint16_t *x, uint16_t *y)
{
    int16_t adx, ady;
    float fx, fy;

    if (g_para_valid == 0u) { return 0u; }
    if (XPT2046_ReadRaw(&adx, &ady) == 0u) { return 0u; }

    fx = g_para.ax * adx + g_para.ay * ady + g_para.cx;
    fy = g_para.bx * adx + g_para.by * ady + g_para.cy;

    if (fx < 0.0f)   { fx = 0.0f; }
    if (fy < 0.0f)   { fy = 0.0f; }
    if (fx > 239.0f) { fx = 239.0f; }
    if (fy > 319.0f) { fy = 319.0f; }

    *x = (uint16_t)fx;
    *y = (uint16_t)fy;
    return 1u;
}

/* ============================================================
 * 内部 Flash 参数存储
 * ============================================================ */

/* 等待用户点击并读取一组 AD（超时放宽到约 20s，去掉长消抖） */
static uint8_t XPT_WaitTouch(int16_t *adx, int16_t *ady)
{
    volatile uint32_t timeout = 30000000u;   /* 大幅放宽：给用户充足时间看清十字再点 */

    /* 等按下 */
    while (XPT2046_PENIRQ_Read() != XPT2046_PENIRQ_ActiveLevel)
    {
        if (--timeout == 0u) { return 0u; }
    }
    /* 只做极短稳定，避免轻点时手指已松开导致采样数不足 */
    XPT_DelayUS(2000);
    return XPT2046_ReadRaw(adx, ady);
}

/* 从内部 Flash 载入参数：返回 1=有效 */
uint8_t XPT2046_LoadPara(void)
{
    uint32_t flag = *(volatile uint32_t *)XPT_FLASH_FLAG_ADDR;

    if (flag == XPT_FLASH_FLAG)
    {
        memcpy(&g_para, (const void *)XPT_FLASH_PARA_ADDR, sizeof(XPT_Para));
        /* 粗校验：系数不能全 0 */
        if (g_para.ax != 0.0f || g_para.ay != 0.0f || g_para.bx != 0.0f || g_para.by != 0.0f)
        {
            g_para_valid = 1u;
            return 1u;
        }
    }
    g_para_valid = 0u;
    return 0u;
}

/* 查询是否已校准 */
uint8_t XPT2046_IsCalibrated(void)
{
    return g_para_valid;
}

/* 保存参数到内部 Flash */
static void XPT_SavePara(void)
{
    uint32_t *src = (uint32_t *)&g_para;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    FLASH_ErasePage(XPT_FLASH_FLAG_ADDR);

    FLASH_ProgramWord(XPT_FLASH_PARA_ADDR + 0u,  src[0]);
    FLASH_ProgramWord(XPT_FLASH_PARA_ADDR + 4u,  src[1]);
    FLASH_ProgramWord(XPT_FLASH_PARA_ADDR + 8u,  src[2]);
    FLASH_ProgramWord(XPT_FLASH_PARA_ADDR + 12u, src[3]);
    FLASH_ProgramWord(XPT_FLASH_PARA_ADDR + 16u, src[4]);
    FLASH_ProgramWord(XPT_FLASH_PARA_ADDR + 20u, src[5]);
    FLASH_ProgramWord(XPT_FLASH_FLAG_ADDR, XPT_FLASH_FLAG);

    FLASH_Lock();
}

/* ============================================================
 * 交互校准：4 点法，解 6 参数线性方程组
 * 屏幕坐标 240x320（扫描方式6）：
 *   P0(60,80)  P1(60,240)  P2(180,240)  P3(180,80)
 * ============================================================ */
uint8_t XPT2046_RunCalibration(void (*drawCross)(uint16_t, uint16_t))
{
    /* 屏幕参考点（4 个，最后一点用于验证） */
    const uint16_t scr[4][2] = {
        { 60u,  80u },
        { 60u, 240u },
        {180u, 240u },
        {180u,  80u }
    };
    int16_t ad[4][2];       /* 每点读到的原始 AD */
    uint8_t i;

    printf("\r\n==== TOUCH CALIBRATION ====\r\n");
    printf("Please tap each crosshair in turn.\r\n");

    /* 依次显示十字并等待点击 */
    for (i = 0u; i < 4u; i++)
    {
        if (drawCross != (void *)0) { drawCross(scr[i][0], scr[i][1]); }
        printf("[CAL] point %d: screen(%d, %d) ... waiting touch\r\n",
               i + 1u, scr[i][0], scr[i][1]);

        if (XPT_WaitTouch(&ad[i][0], &ad[i][1]) == 0u)
        {
            printf("[CAL] TIMEOUT at point %d, FAIL -> fallback to default para\r\n", i + 1u);
            XPT_FallbackDefault();
            return 0u;
        }
        printf("[CAL]   AD = (%d, %d)\r\n", ad[i][0], ad[i][1]);

        /* 等松手，避免连点 */
        while (XPT2046_PENIRQ_Read() == XPT2046_PENIRQ_ActiveLevel) {}
        XPT_DelayUS(200000);
    }

    /* 用前 3 点解线性方程组：
     * scr_x = ax*ad_x + ay*ad_y + cx
     * scr_y = bx*ad_x + by*ad_y + cy
     * 克拉默法则解 3x3 */
    {
        float x1 = (float)ad[0][0], y1 = (float)ad[0][1];
        float x2 = (float)ad[1][0], y2 = (float)ad[1][1];
        float x3 = (float)ad[2][0], y3 = (float)ad[2][1];
        float u1 = (float)scr[0][0], u2 = (float)scr[1][0], u3 = (float)scr[2][0];
        float v1 = (float)scr[0][1], v2 = (float)scr[1][1], v3 = (float)scr[2][1];

        float det = x1 * (y2 - y3) - x2 * (y1 - y3) + x3 * (y1 - y2);
        if (det == 0.0f)
        {
            printf("[CAL] degenerate points, FAIL -> fallback to default para\r\n");
            XPT_FallbackDefault();
            return 0u;
        }

        /* X 方向系数 */
        g_para.ax = (u1 * (y2 - y3) - u2 * (y1 - y3) + u3 * (y1 - y2)) / det;
        g_para.ay = (x1 * (u2 - u3) - x2 * (u1 - u3) + x3 * (u1 - u2)) / det;
        g_para.cx = (x1 * (u2 * y3 - u3 * y2) - x2 * (u1 * y3 - u3 * y1) + x3 * (u1 * y2 - u2 * y1)) / det;

        /* Y 方向系数 */
        g_para.bx = (v1 * (y2 - y3) - v2 * (y1 - y3) + v3 * (y1 - y2)) / det;
        g_para.by = (x1 * (v2 - v3) - x2 * (v1 - v3) + x3 * (v1 - v2)) / det;
        g_para.cy = (x1 * (v2 * y3 - v3 * y2) - x2 * (v1 * y3 - v3 * y1) + x3 * (v1 * y2 - v2 * y1)) / det;
    }

    /* 用第 4 点验证精度 */
    {
        float tx = g_para.ax * ad[3][0] + g_para.ay * ad[3][1] + g_para.cx;
        float ty = g_para.bx * ad[3][0] + g_para.by * ad[3][1] + g_para.cy;
        float ex = tx - (float)scr[3][0];
        float ey = ty - (float)scr[3][1];
        if (ex < 0.0f) { ex = -ex; }
        if (ey < 0.0f) { ey = -ey; }
        printf("[CAL] verify: calc(%.1f, %.1f) expect(%d, %d) err(%.1f, %.1f)\r\n",
               tx, ty, scr[3][0], scr[3][1], ex, ey);
        if (ex > 60.0f || ey > 60.0f)
        {
            printf("[CAL] error too large, FAIL -> fallback to default para\r\n");
            XPT_FallbackDefault();
            return 0u;
        }
    }

    XPT_SavePara();
    g_para_valid = 1u;
    printf("[CAL] SUCCESS! Parameters saved to internal Flash.\r\n");
    XPT2046_PrintPara();
    return 1u;
}

/* 串口打印当前校准参数 */
void XPT2046_PrintPara(void)
{
    printf("[CAL] para: ax=%.6f ay=%.6f cx=%.3f\r\n", g_para.ax, g_para.ay, g_para.cx);
    printf("[CAL]       bx=%.6f by=%.6f cy=%.3f\r\n", g_para.bx, g_para.by, g_para.cy);
    printf("[CAL] valid=%d\r\n", g_para_valid);
}
