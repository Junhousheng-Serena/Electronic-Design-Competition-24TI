/*
 * ugbw.h — 单位增益带宽测量模块
 *
 * 单路 ADC1 采运放输出, 低频点自参考
 * 扫频 300k~2M, 统一欠采样 Ts=1.1×T, 混叠规避
 */

#ifndef UGBW_H
#define UGBW_H

#include <stdint.h>

#define UGBW_FREQ_MIN     300000UL
#define UGBW_FREQ_MAX     2000000UL
#define UGBW_N_POINTS      25

#define UGBW_ALIAS_MIN    3000.0f
#define UGBW_ALIAS_MARGIN 2000.0f

/* ---- 扫频频点 ---- */
typedef struct {
    uint32_t freq;
    uint32_t load;
} UGBW_FreqPoint_t;

/* ---- 最终结果 ---- */
typedef struct {
    float    f_ugbw;
    uint32_t f_lo;
    uint32_t f_hi;
    float    gain_lo;
    float    gain_hi;
    uint32_t n_measured;
} UGBW_Result_t;

/*
 * 生成频率表 (上电调用一次)
 * 结果可通过 UGBW_GetFreqPoint(idx) 访问
 */
void UGBW_GenFreqTable(void);

/* 获取第 idx 个频点 */
UGBW_FreqPoint_t UGBW_GetFreqPoint(int idx);

/* 动态设置定时器采样率 (period = LOAD 值)
 * UGBW 扫频专用欠采样 Ts=1.1×T, 其他测量恢复 100kHz */
void UGBW_SetTimerPeriod(uint32_t period);
void UGBW_RestoreSampleRate(void);

/* 混叠计算 (诊断用) */
float UGBW_ComputeAlias(float f_sig, uint32_t load);

#endif /* UGBW_H */
