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
 *  k=1 单次折叠, 严格 fs<f 欠采样
 *  尾部 fs/f 偏低是 4MHz Timer 物理极限 (L=1→fs=2M>f 不可用)
 * ================================================================ */
const UGBW_FreqPoint_t gUGBW_FreqTable[UGBW_N_POINTS] = {
    /*  freq(Hz)  LOAD  fs      alias     cyc               */
    {  300000,   14 },  /*  0  f=   300k  fs= 267k  a=  33k  fs/f=0.889  cyc=128 */
    {  324676,   13 },  /*  1  f=   325k  fs= 286k  a=  39k  fs/f=0.880  cyc=140 */
    {  351383,   11 },  /*  2  f=   351k  fs= 333k  a=  18k  fs/f=0.949  cyc=55 */
    {  380286,   11 },  /*  3  f=   380k  fs= 333k  a=  47k  fs/f=0.877  cyc=144 */
    {  411566,   10 },  /*  4  f=   412k  fs= 364k  a=  48k  fs/f=0.884  cyc=135 */
    {  445419,    9 },  /*  5  f=   445k  fs= 400k  a=  45k  fs/f=0.898  cyc=116 */
    {  482057,    8 },  /*  6  f=   482k  fs= 444k  a=  38k  fs/f=0.922  cyc=87 */
    {  521709,    7 },  /*  7  f=   522k  fs= 500k  a=  22k  fs/f=0.958  cyc=44 */
    {  564622,    7 },  /*  8  f=   565k  fs= 500k  a=  65k  fs/f=0.886  cyc=132 */
    {  611064,    6 },  /*  9  f=   611k  fs= 571k  a=  40k  fs/f=0.935  cyc=71 */
    {  661327,    6 },  /* 10  f=   661k  fs= 571k  a=  90k  fs/f=0.864  cyc=161 */
    {  715725,    5 },  /* 11  f=   716k  fs= 667k  a=  49k  fs/f=0.931  cyc=75 */
    {  774597,    5 },  /* 12  f=   775k  fs= 667k  a= 108k  fs/f=0.861  cyc=166 */
    {  838311,    4 },  /* 13  f=   838k  fs= 800k  a=  38k  fs/f=0.954  cyc=49 */
    {  907266,    4 },  /* 14  f=   907k  fs= 800k  a= 107k  fs/f=0.882  cyc=137 */
    {  981893,    4 },  /* 15  f=   982k  fs= 800k  a= 182k  fs/f=0.815  cyc=233 */
    { 1062659,    3 },  /* 16  f=  1063k  fs=1000k  a=  63k  fs/f=0.941  cyc=64 */
    { 1150067,    3 },  /* 17  f=  1150k  fs=1000k  a= 150k  fs/f=0.870  cyc=154 */
    { 1244666,    3 },  /* 18  f=  1245k  fs=1000k  a= 245k  fs/f=0.803  cyc=251 */
    { 1347046,    3 },  /* 19  f=  1347k  fs=1000k  a= 347k  fs/f=0.742  cyc=355 */
    { 1457847,    2 },  /* 20  f=  1458k  fs=1333k  a= 125k  fs/f=0.915  cyc=96 */
    { 1577762,    2 },  /* 21  f=  1578k  fs=1333k  a= 244k  fs/f=0.845  cyc=188 */
    { 1707540,    2 },  /* 22  f=  1708k  fs=1333k  a= 374k  fs/f=0.781  cyc=287 */
    { 1847994,    2 },  /* 23  f=  1848k  fs=1333k  a= 515k  fs/f=0.722  cyc=395 */
    { 1880000,    2 },  /* 24  f=  1880k  fs=1333k  a= 547k  fs/f=0.709  cyc=420 */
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
