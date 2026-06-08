/*
 * slewrate.c — 压摆率测量 (经典正弦→三角波法)
 *
 * 原理:
 *   SR = max(dV/dt) = 2π × f × Vpeak = π × f × Vpp
 *
 *   当频率升高到运放无法以正弦波跟踪时, 波形变三角, Vpp 衰减。
 *   此时的频率 f_limit 和满幅 Vpp 代入公式即得 SR。
 *
 * 判据:
 *   Vpp_current < Vpp_full × 0.95 → 触及 SR 极限
 *   阈值 95% 可在 slewrate.h 中调整
 */

#include "slewrate.h"

/* π × 10000, 用于定点运算 */
#define PI_X10000  31416UL

/* ================================================================
 *  极限判定
 * ================================================================ */
uint8_t SlewRate_isLimited(uint16_t vpp_now, uint16_t vpp_full)
{
    if (vpp_full == 0) return 0;
    /* vpp_now / vpp_full < SR_DROP_THRESHOLD / 100 */
    return ((uint32_t)vpp_now * 100U < (uint32_t)vpp_full * SR_DROP_THRESHOLD);
}

/* ================================================================
 *  SR 计算: SR = π × f × Vpp  (V/μs × 100)
 *
 *  SR_vs     = π × f × Vpp_V
 *  SR_vus    = SR_vs / 1e6
 *  SR_x100   = SR_vus × 100
 *            = π × f × Vpp_V / 10000
 *
 *  用定点:   = PI_X10000 × f × Vpp_V / (10000 × 10000)
 *            = PI_X10000 × f × Vpp_LSB × Vref / (10000 × 10000 × 2^adcBits)
 *
 *  简化为浮点（每个扫频仅调一次, M0+ 无 FPU 但偶尔浮点可接受）:
 * ================================================================ */
uint32_t SlewRate_compute(uint32_t f_limit, uint16_t vpp_full,
                          float vRef, uint8_t adcBits)
{
    if (f_limit == 0 || vpp_full == 0) return 0;

    float vpp_v = (float)vpp_full * vRef / (float)(1UL << adcBits);
    float sr_vs = 3.14159f * (float)f_limit * vpp_v;

    /* V/s → V/μs: /1e6, ×100: /1e4 → 总除 10000 */
    return (uint32_t)(sr_vs / 10000.0f);
}

/* ================================================================
 *  从波形直接算 SR (备用)
 *
 *  SR_vs     = max(|diff|) × Vref/2^bits × fs
 *  SR_x100   = max_slope × Vref × fs × 100 / (2^bits × 1e6)
 *
 *  100kSPS 下最大可测 ≈ 0.33 V/μs
 * ================================================================ */
uint32_t SlewRate_fromWaveform(const uint16_t *buf, int n,
                               uint32_t fs, float vRef, uint8_t adcBits)
{
    uint32_t maxSlope = 0;

    for (int i = 1; i < n; i++) {
        int32_t diff = (int32_t)buf[i] - (int32_t)buf[i - 1];
        if (diff < 0) diff = -diff;
        if ((uint32_t)diff > maxSlope) maxSlope = (uint32_t)diff;
    }

    if (maxSlope == 0) return 0;

    float vPerLSB = vRef / (float)(1UL << adcBits);
    float sr_vs   = (float)maxSlope * vPerLSB * (float)fs;

    return (uint32_t)(sr_vs / 10000.0f);
}
