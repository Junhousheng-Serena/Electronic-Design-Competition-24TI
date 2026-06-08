/*
 * slewrate.h — 压摆率 (Slew Rate) 测量 (经典正弦→三角波法)
 *
 * 原理:
 *   大信号正弦扫频, 当频率升高到运放输出跟不上时,
 *   波形从正弦渐变为三角波, Vpp 开始衰减。
 *   此时 SR = π × f_limit × Vpp_full
 *
 * 流程 (主控层负责扫频, 此模块只做判定):
 *   1. 低频测一次 Vpp_full (作为参考)
 *   2. 逐频点测 Vpp_current
 *   3. 当 Vpp_current < Vpp_full × 0.95, 判定触及 SR 极限
 *   4. 记录当前频率 f_limit, 计算 SR
 *
 * 为什么 100kSPS 也能用:
 *   不依赖逐点 dV/dt 计算, 只需 vmeas 模块测 Vpp
 *   vmeas 的抛物线插值 + 8 次平均在 100kSPS 下测幅很准
 */

#ifndef SLEWRATE_H
#define SLEWRATE_H

#include <stdint.h>

/* SR 极限判定: Vpp 降至满幅的 95% 即认为触及 */
#define SR_DROP_THRESHOLD  95   /* % */

/*
 * 根据极限频率和满幅 Vpp 计算 SR
 *   f_limit  : 触及 SR 极限时的频率 (Hz)
 *   vpp_full : 低频时的满幅 Vpp (LSB)
 *   vRef     : ADC 参考电压 (V)
 *   adcBits  : ADC 分辨率
 *   返回     : SR, 单位 V/μs × 100
 *
 * 公式: SR = π × f_limit × Vpp_full_V
 */
uint32_t SlewRate_compute(uint32_t f_limit, uint16_t vpp_full,
                          float vRef, uint8_t adcBits);

/*
 * 判定当前频点是否已触及 SR 极限
 *   vpp_now  : 当前频点的 Vpp (LSB)
 *   vpp_full : 低频满幅 Vpp (LSB)
 *   返回     : 1 = 已触极限, 0 = 未触及
 */
uint8_t SlewRate_isLimited(uint16_t vpp_now, uint16_t vpp_full);

/*
 * 从波形直接估算 SR (备用: 用于低速运放或验证)
 *   直接求 buffer 中相邻采样点的最大差分
 *   buf     : 运放输出端采样数据
 *   n       : 采样点数
 *   fs      : 采样率 Hz
 *   vRef    : ADC 参考电压 (V)
 *   adcBits : ADC 分辨率
 *
 * 注意: 100kSPS 下最大可测 ≈ 0.33 V/μs, 仅适合 LM358/LM741 量级
 */
uint32_t SlewRate_fromWaveform(const uint16_t *buf, int n,
                               uint32_t fs, float vRef, uint8_t adcBits);

#endif /* SLEWRATE_H */
