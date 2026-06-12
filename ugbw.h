/*
 * ugbw.h — 单位增益带宽测量模块
 *
 * 单路 ADC1 采运放输出, 低频点自参考
 * 扫频 300k~2M, 统一欠采样 fs=f×25/26, 预计算频率表避免运行时混叠陷阱
 *
 * ================================================================
 *  扫频用法:
 *
 *   UGBW_ScanInit();
 *   UGBW_prepNextPoint(0);   // 配 DDS+Timer 第一点
 *
 *   while (1) {
 *       // 等 DMA 完成, 拿到 bufCh1, sampleRate
 *       VMeasResult_t r1 = VMeas_measure(bufCh1, n, 3.3f, 12);
 *
 *       char msg[160];
 *       bool done = UGBW_Process(&r1, msg, sizeof(msg));
 *       if (msg[0]) UART_putString(msg);
 *
 *       if (done) { // 切换到下一阶段
 *           break;
 *       }
 *       UGBW_prepNextPoint(UGBW_getCurrIdx());
 *   }
 * ================================================================
 */

#ifndef UGBW_H
#define UGBW_H

#include <stdint.h>
#include <stdbool.h>
#include "vmeas.h"

/* ---- 频率表 (纯频率, LOAD 由 fs=f*25/26 动态计算) ---- */
#define UGBW_N_POINTS  25

/* 扫频频率表 (对数步进 300k→2M) */
extern const uint32_t gUGBW_FreqTable[UGBW_N_POINTS];

/* ---- 定时器控制 (底层, 保留) ---- */
uint32_t UGBW_ComputeLoad(uint32_t freq);        /* 按 fs=f*25/26 计算 Timer LOAD */
void     UGBW_SetTimerPeriod(uint32_t period);
void     UGBW_RestoreSampleRate(void);            /* 恢复 1MHz (LOAD=3) */

/* 混叠计算 (诊断用) */
float UGBW_ComputeAlias(float f_sig, uint32_t load);

/* ================================================================
 *  UGBW 扫频 API (封装状态机)
 * ================================================================ */

/* 初始化/重置扫频状态机 */
void UGBW_ScanInit(void);

/* 预配下一个扫频频点: DDS 频率 + 定时器 LOAD (欠采样 fs=f×25/26) */
void UGBW_prepNextPoint(int idx);

/* 获取当前/下一点索引 */
int UGBW_getCurrIdx(void);

/* 获取当前频点频率 (Hz) */
uint32_t UGBW_getCurrFreq(void);

/* 获取当前 LOAD 值 */
uint32_t UGBW_getLoad(void);
uint32_t UGBW_getLastFreq(void);

/*
 * UGBW 扫频状态机 — 处理当前频点数据
 *
 *   r1       : ADC1 VMeas 测幅结果 (运放输出)
 *   msgOut   : [out] UART 消息输出缓冲区
 *   msgLen   : 缓冲区大小, 建议 >= 160
 *
 *   返回 true  → -3dB 已找到 (msgOut 含截止频率)
 *   返回 false → 扫频继续    (msgOut 含当前点信息)
 */
bool UGBW_Process(const VMeasResult_t *r1, char *msgOut, int msgLen);

#endif /* UGBW_H */
