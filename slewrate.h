/*
 * slewrate.h — 压摆率测量（过零点斜率法）
 *
 * 原理:
 *   正弦波 v(t) = Vp·sin(2πft)
 *   过零点斜率 = 2πf × Vp = πf × Vpp   ← 正弦区, 随 f 线性增长
 *
 *   SR 极限后:
 *     过零点附近波形被"削平"为直线（三角波化的核心特征）
 *     直线斜率 = 运放 SR, 不再随 f 增长
 *     此时 k_meas = SR_constant
 *
 *   扫频过程中 k_meas 的变化:
 *
 *     k_meas ↑
 *            │              ┌─────────── SR (常数)
 *            │         ╭────╯
 *            │    ╭────╯      正弦区: k = πfVpp (线性增长)
 *            │ ╭──╯
 *            │╱
 *            └──────────────────────→ f
 *                 ↑             ↑
 *              正弦区        SR 饱和区
 *
 *   判据: 扫完全部频点, 取最大 SR 值即为压摆率
 *         (运放 SR 是物理上限, 实测斜率不可能超过它)
 *
 * 为什么过零点:
 *   - 过零点处 cos=1, 斜率最大, 最先触到 SR 限制
 *   - 波峰处斜率为 0, 永远不会触 SR
 *   - 三角波全部直线斜率相同, 过零点处正好代表 SR
 *
 * 不需要判断"是否变成三角波", 不需要 FFT/THD
 *
 * ================================================================
 *  扫频用法 (单通道 ADC0):
 *
 *   SlewRate_Init();
 *   SlewRate_prepNextPoint(0);
 *
 *   while (1) {
 *       // 等 DMA 完成, 拿到 bufCh0, sampleRate
 *       VMeasResult_t r0 = VMeas_measure(bufCh0, n, 3.3f, 12);
 *
 *       uint32_t sr0;
 *       SlewRateResult_t sr_res;
 *       bool done = SlewRate_Process(bufCh0, n, &r0, sampleRate,
 *                                     &sr0, &sr_res);
 *       // 用 sr_res 里的字段自行格式化输出到 UART / 串口屏
 *
 *       if (done) { // SR 已出结果 }
 *
 *       SlewRate_prepNextPoint(SlewRate_getCurrIdx());
 *   }
 * ================================================================
 */

#ifndef SLEWRATE_H
#define SLEWRATE_H

#include <stdint.h>
#include <stdbool.h>
#include "vmeas.h"

/* ---- SR 扫频单次处理结果 ---- */
typedef struct {
    bool     round_done;      /* 本轮扫频是否完成          */
    bool     is_final;        /* round_done 且含最终结果    */
    int      sweep_idx;       /* 当前频点索引 (0~SR_N_POINTS-1) */
    int      total_points;    /* 总扫频点数                */
    uint32_t freq_hz;         /* 当前频点频率 (Hz)         */
    uint32_t slope_x1000;     /* 当前点过零点斜率 ×1000    */
    uint32_t sr_x100;         /* 当前点 SR ×100 (V/μs×100) */
    uint32_t sr_max_x100;     /* 本轮当前最大 SR ×100      */
    uint32_t sr_max_freq;     /* 最大 SR 对应频率 (Hz)     */
    uint32_t sr_final_x100;   /* 最终结果 SR ×100          */
} SlewRateResult_t;

/* ---- 单次过零点斜率 ---- */

/*
 * 过零点附近线性拟合求斜率
 *   buf    : 采样数据
 *   n      : 采样点数
 *   dc     : 直流偏置 (LSB), 来自 vmeas 的 vdc
 *   返回   : 过零点斜率, LSB/采样间隔 × 1000
 *            多个过零点取平均; 返回 0 表示没找到有效过零点
 */
uint32_t SlewRate_zeroCrossSlope(const uint16_t *buf, int n, uint16_t dc);

/*
 * 将过零点斜率换算为 SR
 *   slope_x1000 : SlewRate_zeroCrossSlope() 的返回值
 *   fs          : 采样率 Hz
 *   vRef        : ADC 参考电压 (V)
 *   adcBits     : ADC 分辨率
 *   返回        : SR, 单位 V/μs × 100 (如 350 = 3.50 V/μs)
 */
uint32_t SlewRate_slopeToSR(uint32_t slope_x1000, uint32_t fs,
                            float vRef, uint8_t adcBits);

/* ---- SR 扫频 ---- */

#define SR_N_POINTS  18

/* 扫频频率表 (10kHz ~ 500kHz, 对数步进) */
extern const uint32_t gSR_FreqTable[SR_N_POINTS];

/*
 * 初始化/重置 SR 扫频状态机
 */
void SlewRate_Init(void);

/*
 * 预配下一个 SR 扫频频点: DDS 频率 + 定时器采样率
 *   idx : 频点在 gSR_FreqTable[] 中的索引
 *
 * 固定 LOAD=15 → fs = 32MHz/16 = 2MHz (过采样)
 */
void SlewRate_prepNextPoint(int idx);

/* 获取当前/下一点索引 */
int SlewRate_getCurrIdx(void);

/* 获取当前频点频率 (Hz) */
uint32_t SlewRate_getCurrFreq(void);

/* 获取当前 LOAD 值 */
uint32_t SlewRate_getLoad(void);

/* 获取固定采样率 (Hz) — 2MHz */
uint32_t SlewRate_getSampleRate(void);
uint32_t SlewRate_getLastMaxSR(void);

/*
 * SR 扫频状态机 — 处理当前频点, 扫完全表取最大 SR（纯计算，不产出文本）
 *
 *   bufCh0     : ADC 采样数据
 *   n          : 采样点数
 *   r0         : VMeas 测幅结果 (vdc 用于过零点检测)
 *   sampleRate : 实际采样率 (Hz)
 *   gSR0       : [out] 当前点 SR 值 (V/μs × 100)
 *   result     : [out] 详细结果 (含 per-point 和 final 数据)
 *
 *   返回 true  → 扫完一轮 (result->round_done=true, result->is_final=true)
 *   返回 false → 扫频继续 (result->round_done=false)
 */
bool SlewRate_Process(const uint16_t *bufCh0, int n,
                      const VMeasResult_t *r0,
                      uint32_t sampleRate,
                      volatile uint32_t *gSR0,
                      SlewRateResult_t *result);

#endif /* SLEWRATE_H */
