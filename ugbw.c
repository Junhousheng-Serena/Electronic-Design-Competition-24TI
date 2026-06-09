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
 *  fs = f × 25/26 ≈ 0.962f, 量化后取整, fs≥f时L+1
 * ================================================================ */
const UGBW_FreqPoint_t gUGBW_FreqTable[UGBW_N_POINTS] = {
    /*  freq(Hz)  LOAD  fs      alias        */
    {  300000,   13 },  /*  0  fs= 286k  a=  14k  fs/f=0.952 */
    {  324676,   12 },  /*  1  fs= 308k  a=  17k  fs/f=0.948 */
    {  351383,   11 },  /*  2  fs= 333k  a=  18k  fs/f=0.949 */
    {  380286,   10 },  /*  3  fs= 364k  a=  17k  fs/f=0.956 */
    {  411566,    9 },  /*  4  fs= 400k  a=  12k  fs/f=0.972 */
    {  445419,    9 },  /*  5  fs= 400k  a=  45k  fs/f=0.898 */
    {  482057,    8 },  /*  6  fs= 444k  a=  38k  fs/f=0.922 */
    {  521709,    7 },  /*  7  fs= 500k  a=  22k  fs/f=0.958 */
    {  564622,    7 },  /*  8  fs= 500k  a=  65k  fs/f=0.886 */
    {  611064,    6 },  /*  9  fs= 571k  a=  40k  fs/f=0.935 */
    {  661327,    6 },  /* 10  fs= 571k  a=  90k  fs/f=0.864 */
    {  715725,    5 },  /* 11  fs= 667k  a=  49k  fs/f=0.931 */
    {  774597,    5 },  /* 12  fs= 667k  a= 108k  fs/f=0.861 */
    {  838311,    4 },  /* 13  fs= 800k  a=  38k  fs/f=0.954 */
    {  907266,    4 },  /* 14  fs= 800k  a= 107k  fs/f=0.882 */
    {  981893,    4 },  /* 15  fs= 800k  a= 182k  fs/f=0.815 */
    { 1062659,    3 },  /* 16  fs=1000k  a=  63k  fs/f=0.941 */
    { 1150067,    3 },  /* 17  fs=1000k  a= 150k  fs/f=0.870 */
    { 1244666,    3 },  /* 18  fs=1000k  a= 245k  fs/f=0.803 */
    { 1347046,    3 },  /* 19  fs=1000k  a= 347k  fs/f=0.742 */
    { 1457847,    2 },  /* 20  fs=1333k  a= 125k  fs/f=0.915 */
    { 1577762,    2 },  /* 21  fs=1333k  a= 244k  fs/f=0.845 */
    { 1707540,    2 },  /* 22  fs=1333k  a= 374k  fs/f=0.781 */
    { 1847994,    2 },  /* 23  fs=1333k  a= 515k  fs/f=0.722 */
    { 1920000,    2 },  /* 24  fs=1333k  a= 587k  fs/f=0.694 */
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
