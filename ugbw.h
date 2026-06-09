/*
 * ugbw.h — 单位增益带宽测量模块
 *
 * 单路 ADC1 采运放输出, 低频点自参考
 * 扫频 300k~2M, 统一欠采样, 预计算频率表避免运行时混叠陷阱
 */

#ifndef UGBW_H
#define UGBW_H

#include <stdint.h>

/* ---- 频率表 ---- */
typedef struct {
    uint32_t freq;   /* DDS 输出频率 Hz  */
    uint32_t load;   /* Timer LOAD 值    */
} UGBW_FreqPoint_t;

#define UGBW_N_POINTS  25

/* 预计算频率表 (对数步进 300k→2M, 已微调避开 alias≈0/Nyquist 的点) */
extern const UGBW_FreqPoint_t gUGBW_FreqTable[UGBW_N_POINTS];

/* ---- 定时器控制 ---- */
void UGBW_SetTimerPeriod(uint32_t period);
void UGBW_RestoreSampleRate(void);  /* 恢复 1MHz (LOAD=3) */

/* 混叠计算 (诊断用) */
float UGBW_ComputeAlias(float f_sig, uint32_t load);

#endif /* UGBW_H */
