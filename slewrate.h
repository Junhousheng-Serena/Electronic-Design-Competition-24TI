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
 *   判据: 频率翻倍了, 测到的斜率没翻 → SR 已饱和 → 当前斜率即 SR
 *
 * 为什么过零点:
 *   - 过零点处 cos=1, 斜率最大, 最先触到 SR 限制
 *   - 波峰处斜率为 0, 永远不会触 SR
 *   - 三角波全部直线斜率相同, 过零点处正好代表 SR
 *
 * 不需要判断"是否变成三角波", 不需要 FFT/THD
 *
 * ================================================================
 *  扫频用法:
 *
 *   // 1. 初始化
 *   SlewRate_Init();
 *   SlewRate_prepNextPoint(0);   // 配 DDS+Timer 第一点
 *
 *   while (1) {
 *       // 2. 等 DMA 完成, 拿到 bufCh0/bufCh1, sampleRate
 *       VMeasResult_t r0 = VMeas_measure(bufCh0, n, 3.3f, 12);
 *       VMeasResult_t r1 = VMeas_measure(bufCh1, n, 3.3f, 12);
 *
 *       // 3. 处理当前点
 *       char msg[160];
 *       volatile uint32_t sr0, sr1;
 *       SlewRate_Process(bufCh0, bufCh1, n, &r0, &r1, sampleRate,
 *                        &sr0, &sr1, msg, sizeof(msg));
 *       if (msg[0]) UART_putString(msg);
 *
 *       // 4. 准备下一点
 *       SlewRate_prepNextPoint(SlewRate_getCurrIdx());
 *   }
 * ================================================================
 */

#ifndef SLEWRATE_H
#define SLEWRATE_H

#include <stdint.h>
#include <stdbool.h>
#include "vmeas.h"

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

/* 扫频阶段 */
typedef enum {
    SR_PHASE_REF,       /* 最低频点取基准斜率 */
    SR_PHASE_SWEEP      /* 逐点扫频, 检测斜率饱和 */
} SRSweepPhase_t;

/*
 * 初始化/重置 SR 扫频状态机
 * 调用时机: 测试开始前, 或切回 SR 阶段时
 */
void SlewRate_Init(void);

/*
 * 预配下一个 SR 扫频频点: DDS 频率 + 定时器采样率
 *   idx : 频点在 gSR_FreqTable[] 中的索引
 *
 * 固定 LOAD=15 → fs = 32MHz/16 = 2MHz (过采样)
 * DDS 频率直接写目标频率, 无需混叠修正 (fs >> f)
 */
void SlewRate_prepNextPoint(int idx);

/*
 * 获取当前/下一点索引, 供 prepNextPoint() 使用
 * SlewRate_Process() 内部已推进索引, 调用后在底部取 idx 即可
 */
int SlewRate_getCurrIdx(void);

/*
 * 获取当前频点频率 (Hz)
 * 用于调试变量 gFreq1_x100 等
 */
uint32_t SlewRate_getCurrFreq(void);

/*
 * 获取当前 LOAD 值
 */
uint32_t SlewRate_getLoad(void);

/*
 * 获取固定采样率 (Hz) — 2MHz
 */
uint32_t SlewRate_getSampleRate(void);

/*
 * SR 扫频状态机 — 处理当前频点数据
 *
 *   bufCh0    : ADC0 采样数据 (直接回采)
 *   bufCh1    : ADC1 采样数据 (运放输出)
 *   n         : 采样点数
 *   r0, r1    : VMeas 测幅结果 (vdc 用于过零点检测)
 *   sampleRate: 实际采样率 (Hz)
 *   gSR0/gSR1 : [out] SR 值写入调试变量 (V/μs × 100)
 *   msgOut    : [out] UART 消息输出缓冲区
 *   msgLen    : 缓冲区大小, 建议 >= 160
 *
 *   返回 true  → SR 已找到 (msgOut 含结果)
 *   返回 false → 扫频继续 (msgOut 含当前点信息, 可能为空)
 *
 *   调用者需确保 msgOut 至少 160 字节
 */
bool SlewRate_Process(const uint16_t *bufCh0, const uint16_t *bufCh1, int n,
                      const VMeasResult_t *r0, const VMeasResult_t *r1,
                      uint32_t sampleRate,
                      volatile uint32_t *gSR0, volatile uint32_t *gSR1,
                      char *msgOut, int msgLen);

#endif /* SLEWRATE_H */
