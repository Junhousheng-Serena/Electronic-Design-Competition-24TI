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
 *       UGBWResult_t ugbw_res;
 *       bool done = UGBW_Process(&r1, &ugbw_res);
 *       // 用 ugbw_res 里的字段自行格式化输出到 UART / 串口屏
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

/* ---- UGBW 扫频单次处理结果 ---- */
typedef struct {
    bool     found;           /* -3dB 已找到               */
    bool     is_ref;          /* 当前正在采集参考点         */
    bool     error;           /* 参考点无信号              */
    bool     not_reached;     /* 扫完全表未达到 -3dB       */
    int      sweep_idx;       /* 当前频点索引              */
    uint32_t freq_hz;         /* 当前频点频率 (Hz)         */
    uint16_t vpp_lsb;         /* 当前 Vpp (LSB)            */
    float    vpp_ref;         /* 参考 Vpp (LSB)            */
    float    gain_norm;       /* 归一化增益                */
    float    fs_khz;          /* 实际采样率 (kHz)          */
    float    fa_khz;          /* 混叠频率 (kHz)            */
    uint32_t load;            /* 当前 Timer LOAD           */
    float    f_3db;           /* -3dB 截止频率 (Hz)        */
    float    gain_lo;         /* lo 频点增益 (低频, >0.707) */
    float    gain_hi;         /* hi 频点增益 (高频, <0.707) */
    uint32_t freq_lo;         /* lo 频点频率 (Hz) — 仍在 0.707 以上 */
    uint32_t freq_hi;         /* hi 频点频率 (Hz) — 已跌破 0.707   */
} UGBWResult_t;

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
 * UGBW 扫频状态机 — 处理当前频点数据（纯计算，不产出文本）
 *
 *   r1       : ADC1 VMeas 测幅结果 (运放输出)
 *   result   : [out] 详细结果
 *
 *   返回 true  → -3dB 已找到 (result->found=true)
 *   返回 false → 扫频继续
 */
bool UGBW_Process(const VMeasResult_t *r1, UGBWResult_t *result);

#endif /* UGBW_H */
