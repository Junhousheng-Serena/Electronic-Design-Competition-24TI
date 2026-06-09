/*
 * ugbw.h — 单位增益带宽测量模块
 *
 * 单路 ADC1 采运放输出, 低频点自参考
 * 扫频 300k~2M, 统一欠采样, 预计算频率表避免运行时混叠陷阱
 */

#ifndef UGBW_H
#define UGBW_H

#include <stdint.h>

/* ---- 频率表 (纯频率, LOAD 由 fs=f*25/26 动态计算) ---- */
#define UGBW_N_POINTS  25

/* 扫频频率表 (对数步进 300k→2M) */
extern const uint32_t gUGBW_FreqTable[UGBW_N_POINTS];

/* ---- 定时器控制 ---- */
uint32_t UGBW_ComputeLoad(uint32_t freq);        /* 按 fs=f*25/26 计算 Timer LOAD */
void     UGBW_SetTimerPeriod(uint32_t period);
void     UGBW_RestoreSampleRate(void);            /* 恢复 1MHz (LOAD=3) */

/* 混叠计算 (诊断用) */
float UGBW_ComputeAlias(float f_sig, uint32_t load);

#endif /* UGBW_H */
