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
 *  SR 扫频状态机:
 *   阶段1 REF : 最低频(10kHz)取基准斜率, 确认正弦区
 *   阶段2 SWEEP: 逐点扫频, 检测斜率饱和
 *
 *   判据: 实测斜率 / 预期斜率 < 0.5
 *         预期斜率 = 基准斜率 × (f_cur / f_ref)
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
 *  SR 扫频频率表 (10kHz ~ 500kHz, 对数步进, 18点)
 * ================================================================ */
const uint32_t gSR_FreqTable[SR_N_POINTS] = {
     10000,   /*  0 */
     12587,   /*  1 */
     15845,   /*  2 */
     19945,   /*  3 */
     25105,   /*  4 */
     31601,   /*  5 */
     39777,   /*  6 */
     50068,   /*  7 */
     63022,   /*  8 */
     79329,   /*  9 */
     99856,   /* 10 */
    125693,   /* 11 */
    158217,   /* 12 */
    199154,   /* 13 */
    250686,   /* 14 */
    315550,   /* 15 */
    397200,   /* 16 */
    499986,   /* 17 */
};

/* ---- SR 扫频状态 (模块内部) ---- */
static SRSweepPhase_t gSRPhase          = SR_PHASE_REF;
static int           gSRSweepIdx        = 0;
static float         gSRSlopeRef_x1000  = 0.0f;
static float         gSRPrevSlope_x1000 = 0.0f;
static uint32_t      gSRPrevFreq        = 0;

/* ================================================================
 *  SR 扫频 API
 * ================================================================ */

void SlewRate_Init(void)
{
    gSRPhase          = SR_PHASE_REF;
    gSRSweepIdx        = 0;
    gSRSlopeRef_x1000  = 0.0f;
    gSRPrevSlope_x1000 = 0.0f;
    gSRPrevFreq        = 0;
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

/*
 * SlewRate_Process: SR 扫频状态机
 *
 * 返回 true  → SR 已找到
 * 返回 false → 扫频继续
 * msgOut 始终写入当前信息, 调用者按需 UART 发送
 */
bool SlewRate_Process(const uint16_t *bufCh0, const uint16_t *bufCh1, int n,
                      const VMeasResult_t *r0, const VMeasResult_t *r1,
                      uint32_t sampleRate,
                      volatile uint32_t *gSR0, volatile uint32_t *gSR1,
                      char *msgOut, int msgLen)
{
    bool found = false;

    if (msgOut && msgLen > 0) msgOut[0] = '\0';

    /* ---- 双通道过零点斜率 ---- */
    uint32_t slope0 = SlewRate_zeroCrossSlope(bufCh0, n, r0->vdc);
    uint32_t slope1 = SlewRate_zeroCrossSlope(bufCh1, n, r1->vdc);

    /* 换算为 SR (V/μs × 100) */
    *gSR0 = SlewRate_slopeToSR(slope0, sampleRate, 3.3f, 12);
    *gSR1 = SlewRate_slopeToSR(slope1, sampleRate, 3.3f, 12);

    uint32_t freq_cur = gSR_FreqTable[gSRSweepIdx];

    if (gSRPhase == SR_PHASE_REF) {
        /* ---- 第0点: 记录基准斜率 ---- */
        if (slope1 > 0) {
            gSRSlopeRef_x1000  = (float)slope1;
            gSRPrevSlope_x1000 = (float)slope1;
            gSRPrevFreq        = freq_cur;
            gSRPhase           = SR_PHASE_SWEEP;
            gSRSweepIdx        = 1;

            if (msgOut) {
                sprintf(msgOut,
                    "## SR_REF: f=%luHz slp0=%lu slp1=%lu_x1000 "
                    "SR0=%lu SR1=%lu fs=%lukHz\r\n",
                    (unsigned long)freq_cur,
                    (unsigned long)slope0, (unsigned long)slope1,
                    (unsigned long)*gSR0, (unsigned long)*gSR1,
                    (unsigned long)(sampleRate / 1000UL));
            }
        } else {
            if (msgOut) {
                sprintf(msgOut,
                    "## SR_ERR: no zero-crossing at ref freq!\r\n");
            }
        }
    } else {  /* SR_PHASE_SWEEP */
        /*
         * 预期斜率 = 基准斜率 × (f_cur / f_ref)
         * 正弦区过零点斜率 = π·Vpp·f, 与 f 成正比
         */
        float expected = gSRSlopeRef_x1000
                       * (float)freq_cur / (float)gSR_FreqTable[0];
        float ratio = (expected > 0.1f)
                    ? (float)slope1 / expected
                    : 1.0f;

        if (msgOut) {
            sprintf(msgOut,
                "SR#%2d f=%6luHz slp=%5lu_x1000 exp=%.0f ratio=%.3f "
                "SR0=%lu SR1=%lu\r\n",
                gSRSweepIdx, (unsigned long)freq_cur,
                (unsigned long)slope1, (double)expected, (double)ratio,
                (unsigned long)*gSR0, (unsigned long)*gSR1);
        }

        /*
         * SR 饱和判据:
         *   实测/预期 < 0.5 且已跑 2 点以上
         *   频率涨了但斜率没跟上 → SR 已限制输出
         */
        if (ratio < 0.5f && gSRSweepIdx > 1) {
            /* SR 取当前点 SR 值 */
            if (msgOut) {
                int len = strlen(msgOut);
                sprintf(msgOut + len,
                    ">>> SR=%.2fV/us @ f=%luHz "
                    "(slp=%lu_x1000 ratio=%.3f) <<<\r\n",
                    (double)*gSR1 / 100.0,
                    (unsigned long)freq_cur,
                    (unsigned long)slope1, (double)ratio);
            }

            /* 重新开始 SR 扫频 */
            gSRPhase    = SR_PHASE_REF;
            gSRSweepIdx = 0;
            found = true;
        } else {
            gSRPrevSlope_x1000 = (float)slope1;
            gSRPrevFreq        = freq_cur;
            gSRSweepIdx++;

            if (gSRSweepIdx >= SR_N_POINTS) {
                if (msgOut) {
                    int len = strlen(msgOut);
                    sprintf(msgOut + len,
                        ">>> SR NOT REACHED (>500kHz), restart <<<\r\n");
                }
                gSRPhase    = SR_PHASE_REF;
                gSRSweepIdx = 0;
            }
        }
    }

    return found;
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
