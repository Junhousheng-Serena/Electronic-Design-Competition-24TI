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
 */

#ifndef SLEWRATE_H
#define SLEWRATE_H

#include <stdint.h>

/*
 * 过零点附近线性拟合求斜率
 *   buf    : 采样数据
 *   n      : 采样点数
 *   dc     : 直流偏置 (LSB), 来自 vmeas 的 vdc
 *   返回   : 过零点斜率, LSB/采样间隔 × 1000
 *            多个过零点取平均; 返回 0 表示没找到有效过零点
 *
 * 算法: 5 点最小二乘拟合 y = kx + b
 *       取过零点附近 5 个采样点, Σx=0, Σx²=10
 *       k = Σ(xj × yj) / 10 × 1000
 *
 * 使用: 扫频循环中每个频点调此函数, 得到 k_x1000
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

#endif /* SLEWRATE_H */
