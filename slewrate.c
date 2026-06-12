/*
 * slewrate.c — 过零点斜率法测压摆率
 *
 * 算法:
 *   1. 找到所有上升沿过零点 (buf[i-1] < dc <= buf[i])
 *   2. 每个过零点附近取 4 个采样点:
 *        i-2, i-1  (DC 以下)
 *        i,   i+1  (DC 以上)
 *      x 值相对于过零点的位置: -1.5, -0.5, +0.5, +1.5
 *      Σx² = 2.25+0.25+0.25+2.25 = 5.0
 *   3. 最小二乘斜率 k = Σ(xj × yj) / Σ(xj²)
 *      = (-3×y[i-2] - y[i-1] + y[i] + 3×y[i+1]) / 10
 *   4. 多个过零点取平均
 *   5. 换算为 V/μs × 100
 *
 * 为什么 4 点而非 5 点:
 *   - 4 点对称于过零点 (两边各 2 点)
 *   - 避免混入远离过零点的采样, 那里斜率已开始弯曲
 *
 * ================================================================
 *  SR 扫频:
 *   逐点扫 10k→500k, 每个频点测过零点斜率→换算 SR
 *   扫完全表取最大 SR 值 = 压摆率
 *
 *   原理: 运放 SR 是物理上限, 在任何频率下实测斜率都不可能超过 SR
 *         低频率正弦区: 测到的 SR = πf·Vpp (随 f 增长)
 *         高频率饱和区: 测到的 SR = 常数 (运放真正的 SR)
 *         所以扫完取最大值即压摆率
 *
 *   采样: fs = 2MHz 固定过采样 (LOAD=15)
 * ================================================================
 */

#include "slewrate.h"
#include "AD9910.h"
#include "ti_msp_dl_config.h"
#include <stdio.h>
#include <string.h>

#define SR_TIMER_CLK_HZ  32000000UL
#define SR_LOAD           15UL         /* fs = 32MHz/16 = 2MHz */

/* ================================================================
 *  SR 扫频频率表 (5kHz ~ 100kHz, 对数步进, 18点)
 * ================================================================ */
const uint32_t gSR_FreqTable[SR_N_POINTS] = {
      5000,   /*  0 */
      5964,   /*  1 */
      7113,   /*  2 */
      8483,   /*  3 */
     10118,   /*  4 */
     12068,   /*  5 */
     14393,   /*  6 */
     17167,   /*  7 */
     20476,   /*  8 */
     24422,   /*  9 */
     29129,   /* 10 */
     34743,   /* 11 */
     41439,   /* 12 */
     49425,   /* 13 */
     58951,   /* 14 */
     70312,   /* 15 */
     83864,   /* 16 */
    100027,   /* 17 */
};

/* ---- SR 扫频状态 (模块内部) ---- */
static int      gSRSweepIdx   = 0;
static uint32_t gSRMax_x100   = 0;      /* 本轮扫到的最大 SR × 100 */
static uint32_t gSRMaxFreq    = 0;      /* 最大 SR 对应的频率     */
static uint32_t gSRLastMax    = 0;      /* 上轮最终 SR × 100     */

/* ================================================================
 *  SR 扫频 API
 * ================================================================ */

void SlewRate_Init(void)
{
    gSRSweepIdx = 0;
    gSRMax_x100 = 0;
    gSRMaxFreq  = 0;
}

void SlewRate_prepNextPoint(int idx)
{
    uint32_t target_freq = gSR_FreqTable[idx];

    /* DDS 频率: 直接写目标频率, 过采样无需混叠修正 */
    Freq_convert((float)target_freq);
    AD9910_Delay_ms(1);

    /* 固定 LOAD=15 → fs = 32MHz/16 = 2MHz */
    DL_TimerA_setLoadValue(TIMER_0_INST, SR_LOAD);
    AD9910_Delay_ms(1);
}

int SlewRate_getCurrIdx(void)
{
    return gSRSweepIdx;
}

uint32_t SlewRate_getCurrFreq(void)
{
    return gSR_FreqTable[gSRSweepIdx];
}

uint32_t SlewRate_getLoad(void)
{
    return SR_LOAD;
}

uint32_t SlewRate_getSampleRate(void)
{
    return SR_TIMER_CLK_HZ / (SR_LOAD + 1UL);
}

uint32_t SlewRate_getLastMaxSR(void)
{
    return gSRLastMax;
}

/*
 * SlewRate_Process: 单通道 SR 扫频
 *
 * 每个频点测过零点斜率 → 换算 SR → 更新 max
 * 扫完全表后报告最终结果并自重置
 */
bool SlewRate_Process(const uint16_t *bufCh0, int n,
                      const VMeasResult_t *r0,
                      uint32_t sampleRate,
                      volatile uint32_t *gSR0,
                      char *msgOut, int msgLen)
{
    bool round_done = false;

    if (msgOut && msgLen > 0) msgOut[0] = '\0';

    uint32_t freq_cur = gSR_FreqTable[gSRSweepIdx];

    /* ---- 过零点斜率 → SR ---- */
    uint32_t slope0  = SlewRate_zeroCrossSlope(bufCh0, n, r0->vdc);
    *gSR0            = SlewRate_slopeToSR(slope0, sampleRate, 3.3f, 12);

    /* ---- 更新最大 SR ---- */
    if (*gSR0 > gSRMax_x100) {
        gSRMax_x100 = *gSR0;
        gSRMaxFreq  = freq_cur;
    }

    /* ---- 当前点信息 ---- */
    if (msgOut) {
        sprintf(msgOut,
            "SR#%2d f=%6luHz slp=%5lu_x1000 SR0=%lu_x100 "
            "max=%lu_x100 @%luHz\r\n",
            gSRSweepIdx, (unsigned long)freq_cur,
            (unsigned long)slope0, (unsigned long)*gSR0,
            (unsigned long)gSRMax_x100, (unsigned long)gSRMaxFreq);
    }

    /* ---- 推进到下一点 ---- */
    gSRSweepIdx++;

    if (gSRSweepIdx >= SR_N_POINTS) {
        /* 一轮扫完, 输出最终结果 */
        if (msgOut) {
            int len = strlen(msgOut);
            sprintf(msgOut + len,
                ">>> SR=%.2fV/us @ f=%luHz (max over %d points) <<<\r\n",
                (double)gSRMax_x100 / 100.0,
                (unsigned long)gSRMaxFreq,
                SR_N_POINTS);
        }

        /* 保存最终结果, 供外部滑动平均取用 */
        gSRLastMax = gSRMax_x100;

        /* 重置, 准备下一轮 */
        gSRSweepIdx = 0;
        gSRMax_x100 = 0;
        gSRMaxFreq  = 0;
        round_done  = true;
    }

    return round_done;
}

/* ================================================================
 *  过零点斜率 (LSB/采样间隔 × 1000)
 * ================================================================ */
uint32_t SlewRate_zeroCrossSlope(const uint16_t *buf, int n, uint16_t dc)
{
    int32_t sumSlope_x1000 = 0;
    int     count          = 0;

    /*
     * 扫描所有可能的上升沿过零点
     * i 从 2 开始, i-2 才有效; i+1 < n
     *
     *          y[-2]     y[-1]      y[0]     y[1]
     *           ↓         ↓          ↓        ↓
     * 索引:   i-2       i-1         i      i+1
     *         DC以下    DC以下     DC以上  DC以上
     *  x:     -1.5      -0.5       0.5     1.5
     * 2x:      -3        -1         1       3
     *
     * k = Σ(2xj × yj) / Σ(2xj)² × 2   (乘 2 消分母)
     *   = (-3y0 - y1 + y2 + 3y3) / (9+1+1+9) × 2
     *   = (-3y0 - y1 + y2 + 3y3) / 20 × 2
     *   = (-3y0 - y1 + y2 + 3y3) / 10
     *
     * 即 numerator = -3×buf[i-2] - buf[i-1] + buf[i] + 3×buf[i+1]
     * (dc 在减法中抵消, 因为 Σxj = 0)
     */
    for (int i = 2; i < n - 1; i++) {
        if (buf[i - 1] < dc && buf[i] >= dc) {
            int16_t y_m2 = (int16_t)buf[i - 2] - (int16_t)dc;
            int16_t y_m1 = (int16_t)buf[i - 1] - (int16_t)dc;
            int16_t y_p0 = (int16_t)buf[i]     - (int16_t)dc;
            int16_t y_p1 = (int16_t)buf[i + 1] - (int16_t)dc;

            int32_t num = -3 * (int32_t)y_m2
                          - 1 * (int32_t)y_m1
                          + 1 * (int32_t)y_p0
                          + 3 * (int32_t)y_p1;

            /* k = num / 10,  放大 1000 倍: k_x1000 = num * 100 */
            int32_t slope_x1000 = num * 100;

            sumSlope_x1000 += slope_x1000;
            count++;
        }
    }

    if (count == 0) return 0;

    /* 所有过零点的平均斜率（带四舍五入） */
    if (sumSlope_x1000 >= 0) {
        return (uint32_t)((sumSlope_x1000 + count / 2) / count);
    } else {
        return (uint32_t)((-sumSlope_x1000 + count / 2) / count);
    }
}

/* ================================================================
 *  斜率 → SR
 * ================================================================ */
uint32_t SlewRate_slopeToSR(uint32_t slope_x1000, uint32_t fs,
                            float vRef, uint8_t adcBits)
{
    if (slope_x1000 == 0 || fs == 0) return 0;

    /*
     * slope_LSB_per_sample = slope_x1000 / 1000
     * slope_Vps   = slope_LSB_per_sample × vPerLSB × fs
     * slope_Vμs   = slope_Vps / 1e6
     * SR_x100     = slope_Vμs × 100
     *
     * 合并: SR_x100 = slope_x1000 × vPerLSB × fs / 1e7
     */

    float vPerLSB = vRef / (float)(1UL << adcBits);
    float sr_x100 = (float)slope_x1000 * vPerLSB * (float)fs / 1e7f;

    return (uint32_t)sr_x100;
}
