/*
 * ugbw.c — 单位增益带宽测量模块 (实现)
 *
 * 频率表生成 + 采样率控制 + 混叠计算
 * 逐点扫频由 main.c while 循环驱动
 */

#include "ugbw.h"
#include "ti_msp_dl_config.h"
#include "AD9910.h"
#include <math.h>

#define TIMER_CLK_HZ  4000000UL

/* ---- 模块状态 ---- */
static UGBW_FreqPoint_t gFreqTable[UGBW_N_POINTS];
static uint8_t          gTableReady = 0;

/* ================================================================
 *  定时器控制
 * ================================================================ */
void UGBW_SetTimerPeriod(uint32_t period)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = period;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}

void UGBW_RestoreSampleRate(void)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = 39U;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}

/* ================================================================
 *  混叠计算
 * ================================================================ */
float UGBW_ComputeAlias(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    int   k  = (int)roundf(f_sig / fs);
    return fabsf(f_sig - (float)k * fs);
}

static int aliasOk(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    float fa = UGBW_ComputeAlias(f_sig, load);
    if (fa < UGBW_ALIAS_MIN) return 0;
    if (fa > fs * 0.5f - UGBW_ALIAS_MARGIN) return 0;
    return 1;
}

/* ================================================================
 *  频率表生成
 * ================================================================ */
void UGBW_GenFreqTable(void)
{
    float ratio = powf((float)UGBW_FREQ_MAX / (float)UGBW_FREQ_MIN,
                       1.0f / (float)(UGBW_N_POINTS - 1));

    for (int i = 0; i < UGBW_N_POINTS; i++) {
        float    f_ideal = (float)UGBW_FREQ_MIN * powf(ratio, (float)i);
        float    f_use   = f_ideal;
        uint32_t load;

        if (f_ideal < (float)UGBW_FREQ_THRESH) {
            float fs_target = 25.0f * f_ideal;
            int   L         = (int)roundf((float)TIMER_CLK_HZ / fs_target) - 1;
            if (L < 0) L = 0;
            load = (uint32_t)L;
        } else {
            int L0 = (int)roundf(4.4e6f / f_ideal) - 1;
            if (L0 < 0) L0 = 0;
            if (L0 > 65535) L0 = 65535;

            int   bestL = -1;
            float bestF = f_ideal;

            for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                int Lt = L0 + dL;
                if (Lt < 0 || Lt > 65535) continue;
                if (aliasOk(f_ideal, (uint32_t)Lt)) {
                    bestL = Lt; bestF = f_ideal;
                }
            }

            if (bestL < 0) {
                float offsets[] = {1.005f,0.995f,1.01f,0.99f,1.015f,0.985f};
                int nOff = sizeof(offsets)/sizeof(offsets[0]);
                for (int oi = 0; oi < nOff && bestL < 0; oi++) {
                    float ft = f_ideal * offsets[oi];
                    if (ft < (float)UGBW_FREQ_MIN || ft > (float)UGBW_FREQ_MAX)
                        continue;
                    for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                        int Lt = L0 + dL;
                        if (Lt < 0 || Lt > 65535) continue;
                        if (aliasOk(ft, (uint32_t)Lt)) {
                            bestL = Lt; bestF = ft;
                        }
                    }
                }
            }

            if (bestL < 0) { bestL = L0; bestF = f_ideal; }
            load = (uint32_t)bestL;
            f_use = bestF;
        }

        gFreqTable[i].freq = (uint32_t)(f_use + 0.5f);
        gFreqTable[i].load = load;
    }

    gTableReady = 1;
}

UGBW_FreqPoint_t UGBW_GetFreqPoint(int idx)
{
    if (!gTableReady) { UGBW_GenFreqTable(); }
    return gFreqTable[idx];
}
