/*
 * ugbw.c — 单位增益带宽测量模块
 *
 * 频率表 + 定时器控制 + 混叠计算
 */

#include "ugbw.h"
#include "ti_msp_dl_config.h"
#include <math.h>

#define TIMER_CLK_HZ   4000000UL

/* ================================================================
 *  扫频频率表 (纯频率, LOAD 由 UGBW_ComputeLoad() 动态计算)
 *
 *  fs = f × 25/26 ≈ 0.962f, 量化取整, 保证 fs < f 欠采样
 * ================================================================ */
const uint32_t gUGBW_FreqTable[UGBW_N_POINTS] = {
    300000,   /*  0 */
    324676,   /*  1 */
    351383,   /*  2 */
    380286,   /*  3 */
    411566,   /*  4 */
    445419,   /*  5 */
    482057,   /*  6 */
    521709,   /*  7 */
    564622,   /*  8 */
    611064,   /*  9 */
    661327,   /* 10 */
    715725,   /* 11 */
    774597,   /* 12 */
    838311,   /* 13 */
    907266,   /* 14 */
    981893,   /* 15 */
    1062659,  /* 16 */
    1150067,  /* 17 */
    1244666,  /* 18 */
    1347046,  /* 19 */
    1457847,  /* 20 */
    1577762,  /* 21 */
    1707540,  /* 22 */
    1847994,  /* 23 */
    1920000,  /* 24 */
};

/* ================================================================
 *  定时器控制
 *
 *  initTimerMode 之后必须重配 event/publisher, 否则 ADC 丢失触发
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

/* ================================================================
 *  UGBW_ComputeLoad: 按 fs = f × 25/26 计算 Timer LOAD 值
 *
 *  LOAD+1 = TIMER_CLK / fs = TIMER_CLK × 26 / (25 × f)
 *
 *  步骤:
 *   1. 四舍五入到最近整数 LOAD+1
 *   2. 保证 LOAD+1 ≥ 2 (fs_max = 2MHz)
 *   3. 保证严格欠采样: fs < f
 *   4. 防 alias 过近: 若 fs/f > 0.97 则 LOAD+1 (alias 不能太靠近 0)
 * ================================================================ */
uint32_t UGBW_ComputeLoad(uint32_t freq)
{
    uint32_t num, den, load;

    /* LOAD+1 = round(TIMER_CLK * 26 / (25 * freq)) */
    num = TIMER_CLK_HZ * 26UL;
    den = 25UL * freq;
    load = (num + den / 2UL) / den;   /* 四舍五入 */

    if (load < 2UL) {
        load = 2UL;   /* 最小分频, fs_max = 2MHz */
    }
    load -= 1UL;

    /* 保证严格欠采样: TIMER_CLK / (LOAD+1) < freq */
    while (TIMER_CLK_HZ / (load + 1UL) >= freq) {
        load++;
    }

    /* 防 alias 过近 0: 若 fs/f > 0.97 则 LOAD+1
     *   TIMER_CLK * 100 > (LOAD+1) * freq * 97  ⇔  fs/f > 0.97 */
    if (TIMER_CLK_HZ * 100UL > (load + 1UL) * freq * 97UL) {
        load++;
    }

    return load;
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
 *  混叠计算 (诊断用)
 * ================================================================ */
float UGBW_ComputeAlias(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    int   k  = (int)roundf(f_sig / fs);
    return fabsf(f_sig - (float)k * fs);
}
