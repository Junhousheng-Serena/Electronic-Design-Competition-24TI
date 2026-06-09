/*
 * ugbw.c — 单位增益带宽测量模块 (实现)
 *
 * 频率表生成: 欠采样, 以 alias 周期数一致性为目标选 LOAD
 */

#include "ugbw.h"
#include "ti_msp_dl_config.h"
#include "AD9910.h"
#include <math.h>
#include <stdio.h>

#define TIMER_CLK_HZ      4000000UL
#define ADC_BUF_SIZE      1024

/* Alias 周期数范围 (1024 点缓冲区内混叠正弦的完整周期数) */
#define ALIAS_CYCLES_MIN   35
#define ALIAS_CYCLES_MAX   350
#define ALIAS_CYCLES_TGT   150

/* ---- 模块状态 ---- */
static UGBW_FreqPoint_t gFreqTable[UGBW_N_POINTS];
static uint8_t          gTableReady = 0;

/* ================================================================
 *  定时器控制
 *
 *  关键: DL_TimerA_initTimerMode 可能清除 event/publisher 配置,
 *  之后必须重新 enableEvent + setPublisherChanID, 否则 ADC 无触发
 *  startTimer = STOP, 由调用方显式 startCounter
 * ================================================================ */
static void reconfigureTimerEvents(void)
{
    DL_TimerA_enableEvent(TIMER_0_INST,
        DL_TIMERA_EVENT_ROUTE_1, DL_TIMERA_EVENT_ZERO_EVENT);
    DL_TimerA_setPublisherChanID(TIMER_0_INST,
        DL_TIMERA_PUBLISHER_INDEX_0, TIMER_0_INST_PUB_0_CH);

    DL_TimerA_enableEvent(TIMER_0_INST,
        DL_TIMERA_EVENT_ROUTE_2, DL_TIMERA_EVENT_ZERO_EVENT);
    DL_TimerA_setPublisherChanID(TIMER_0_INST,
        DL_TIMERA_PUBLISHER_INDEX_1, TIMER_0_INST_PUB_1_CH);
}

void UGBW_SetTimerPeriod(uint32_t period)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = period;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_STOP;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);

    reconfigureTimerEvents();
}

/* 恢复默认采样率 1MHz (LOAD=3) */
void UGBW_RestoreSampleRate(void)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = 3U;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_STOP;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);

    reconfigureTimerEvents();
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

static float aliasScore(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    int   k  = (int)roundf(f_sig / fs);
    float fa = fabsf(f_sig - (float)k * fs);

    if (fa < 3000.0f) return -1.0f;
    if (fa > fs * 0.5f - 3000.0f) return -1.0f;

    float cycles = (float)ADC_BUF_SIZE * fa / fs;
    return cycles;
}

static uint32_t pickLoad(float *p_freq)
{
    float f_sig = *p_freq;

    int L_center = (int)roundf(TIMER_CLK_HZ * 1.1f / f_sig) - 1;
    if (L_center < 0) L_center = 0;
    if (L_center > 65534) L_center = 65534;

    int    bestL      = -1;
    float  bestDist   = 1e9f;
    float  bestF      = f_sig;

    int L_min = L_center - 15; if (L_min < 1) L_min = 1;
    int L_max = L_center + 15; if (L_max > 65534) L_max = 65534;

    for (int Lt = L_min; Lt <= L_max; Lt++) {
        float cyc = aliasScore(f_sig, (uint32_t)Lt);
        if (cyc < 0.0f) continue;
        if (cyc < (float)ALIAS_CYCLES_MIN || cyc > (float)ALIAS_CYCLES_MAX) continue;

        float dist = fabsf(cyc - (float)ALIAS_CYCLES_TGT);
        if (dist < bestDist) {
            bestDist  = dist;
            bestL     = Lt;
            bestF     = f_sig;
        }
    }

    if (bestL < 0) {
        float offsets[] = { 1.005f, 0.995f, 1.01f, 0.99f, 1.015f, 0.985f,
                            1.02f, 0.98f, 1.025f, 0.975f, 1.03f, 0.97f };
        int nOff = sizeof(offsets) / sizeof(offsets[0]);

        for (int oi = 0; oi < nOff; oi++) {
            float ft = f_sig * offsets[oi];
            if (ft < (float)UGBW_FREQ_MIN || ft > (float)UGBW_FREQ_MAX)
                continue;
            int Lc = (int)roundf(TIMER_CLK_HZ * 1.1f / ft) - 1;
            if (Lc < 0) Lc = 0;
            if (Lc > 65534) Lc = 65534;
            int Lmi = Lc - 15; if (Lmi < 1) Lmi = 1;
            int Lma = Lc + 15; if (Lma > 65534) Lma = 65534;

            for (int Lt = Lmi; Lt <= Lma; Lt++) {
                float cyc = aliasScore(ft, (uint32_t)Lt);
                if (cyc < 0.0f) continue;
                if (cyc < (float)ALIAS_CYCLES_MIN || cyc > (float)ALIAS_CYCLES_MAX) continue;

                float dist = fabsf(cyc - (float)ALIAS_CYCLES_TGT);
                if (dist < bestDist) {
                    bestDist  = dist;
                    bestL     = Lt;
                    bestF     = ft;
                }
            }
            if (bestL >= 0 && bestDist < 20.0f) break;
        }
    }

    if (bestL < 0) {
        for (int Lt = L_min; Lt <= L_max; Lt++) {
            float cyc = aliasScore(f_sig, (uint32_t)Lt);
            if (cyc < 0.0f) continue;
            float dist = fabsf(cyc - (float)ALIAS_CYCLES_TGT);
            if (dist < bestDist) { bestDist = dist; bestL = Lt; bestF = f_sig; }
        }
    }

    if (bestL < 0) { bestL = L_center; bestF = f_sig; }

    *p_freq = bestF;
    return (uint32_t)bestL;
}

/* ================================================================
 *  频率表生成
 * ================================================================ */
void UGBW_GenFreqTable(void)
{
    float ratio = powf((float)UGBW_FREQ_MAX / (float)UGBW_FREQ_MIN,
                       1.0f / (float)(UGBW_N_POINTS - 1));

    for (int i = 0; i < UGBW_N_POINTS; i++) {
        float f_use = (float)UGBW_FREQ_MIN * powf(ratio, (float)i);
        uint32_t load = pickLoad(&f_use);

        gFreqTable[i].freq = (uint32_t)(f_use + 0.5f);
        gFreqTable[i].load = load;

        /* 验证输出 */
        {
            float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
            float fa = UGBW_ComputeAlias(f_use, load);
            float cyc = (float)ADC_BUF_SIZE * fa / fs;
            char b[80];
            sprintf(b, "  tbl[%2d]: f=%7lu Hz  L=%3lu  fs=%6.0fk  a=%6.0fk  cyc=%.0f\r\n",
                    i, (unsigned long)gFreqTable[i].freq, (unsigned long)load,
                    (double)fs / 1000.0, (double)fa / 1000.0, (double)cyc);
            DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)'\r');
            DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)'\n');
            {
                const char *s = b;
                while (*s) DL_UART_Main_transmitDataBlocking(
                    UART_0_INST, (uint8_t)(*s++));
            }
        }
    }

    gTableReady = 1;
}

UGBW_FreqPoint_t UGBW_GetFreqPoint(int idx)
{
    if (!gTableReady) { UGBW_GenFreqTable(); }
    return gFreqTable[idx];
}
