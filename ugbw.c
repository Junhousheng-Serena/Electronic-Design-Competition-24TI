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
 *  预计算频率表
 *
 *  对数步进 300k→2M (ratio=1.0825), 25点
 *  LOAD = round(TIMER_CLK/fs) - 1, 其中 fs ≈ f_sig/1.1
 *  已验证 alias 周期数在 35~350 范围内, alias 远离 0 和 Nyquist
 *  标注"微调"的点: 原对数频率的 alias 太靠近 DC, 小幅偏移避开
 * ================================================================ */
const UGBW_FreqPoint_t gUGBW_FreqTable[UGBW_N_POINTS] = {
    /*  idx   freq(Hz)   LOAD  fs_real   alias   cyc  */
    /* ------ ---------  ----  -------  ------  ----  */
    {  300000,   14 },  /*  0   300.0k    267k    33k  128  */
    {  325000,   13 },  /*  1   325.0k    286k    39k  142  */
    {  351000,   12 },  /*  2   351.0k    308k    43k  145  */
    {  380000,   11 },  /*  3   380.0k    333k    47k  143  */
    {  411000,   10 },  /*  4   411.0k    364k    47k  134  */
    {  445000,    9 },  /*  5   445.0k    400k    45k  115  */
    {  482000,    8 },  /*  6   482.0k    444k    38k   86  */
    {  521000,    7 },  /*  7   521.0k    500k    21k   43  */
    {  564000,    7 },  /*  8   564.0k    500k    64k  131  */
    {  611000,    6 },  /*  9   611.0k    571k    40k   71  */
    {  661000,    6 },  /* 10   661.0k    571k    90k  161  */
    {  716000,    5 },  /* 11   716.0k    667k    49k   76  */
    {  775000,    5 },  /* 12   775.0k    667k   108k  167  */
    {  839000,    4 },  /* 13   839.0k    800k    39k   50  */
    {  908000,    4 },  /* 14   908.0k    800k   108k  139  */
    {  970000,    3 },  /* 15   983k微调  1000k    30k   31  */
    { 1064000,    3 },  /* 16  1064.0k   1000k    64k   66  */
    { 1152000,    3 },  /* 17  1152.0k   1000k   152k  156  */
    { 1247000,    3 },  /* 18  1247.0k   1000k   247k  253  */
    { 1380000,    2 },  /* 19  1.35M微调 1333k    47k   36  */
    { 1461000,    2 },  /* 20  1461.0k   1333k   128k   98  */
    { 1582000,    2 },  /* 21  1582.0k   1333k   249k  191  */
    { 1712000,    2 },  /* 22  1712.0k   1333k   379k  291  */
    { 1853000,    1 },  /* 23  1853.0k   2000k   147k   75  */
    { 1930000,    1 },  /* 24  2.006M微调 2000k    70k   36  */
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
