/*
 * static_pwr.c — 静态功耗测量 (基于 DMA+vmeas)
 *
 * 链路:
 *   取样电阻 R_shunt 串在运放电源回路中
 *   仪表运放差分测取样电阻两端压降, 放大 ×Gain
 *   仪表运放输出 → ADC → DMA buffer → vmeas.vdc (均值 LSB)
 *                      ↓
 *      ICC = vdc × Vref/2^bits / (R_shunt × Gain)
 *
 * 不需要手动触发 ADC, 不干预 DMA 时序
 */

#include "static_pwr.h"

uint32_t StaticPwr_LSBtoIcc(uint16_t vdcLSB, float rShunt, float gain,
                            float vRef, uint8_t adcBits)
{
    /*
     * V_ia = vdcLSB × Vref / 2^bits        ← 仪表运放输出电压
     * V_shunt = V_ia / gain                  ← 取样电阻两端压降
     * ICC = V_shunt / R_shunt                ← 电流 (A)
     * ICC_μA = ICC × 1e6
     *
     * 合并: ICC_μA = vdcLSB × Vref × 1e6 / (2^bits × gain × R_shunt)
     */
    float vPerLSB = vRef / (float)(1UL << adcBits);
    float vShunt  = (float)vdcLSB * vPerLSB / gain;
    return (uint32_t)(vShunt / rShunt * 1e6f);
}

uint32_t StaticPwr_computePower(uint32_t icc_uA, float vSupply)
{
    /* P_μW = V_supply × ICC_μA */
    return (uint32_t)(vSupply * (float)icc_uA);
}

/* ================================================================
 *  通用滑动平均 (最近 SLAVG_WINDOW=8 次均值)
 * ================================================================ */

void SlidingAvg_Init(SlidingAvg_t *sa)
{
    sa->count = 0;
    sa->idx   = 0;
}

uint32_t SlidingAvg_Update(SlidingAvg_t *sa, uint32_t value)
{
    sa->history[sa->idx] = value;
    sa->idx = (sa->idx + 1) % SLAVG_WINDOW;
    if (sa->count < SLAVG_WINDOW) {
        sa->count++;
    }

    uint32_t sum = 0;
    for (uint8_t i = 0; i < sa->count; i++) {
        sum += sa->history[i];
    }
    return sum / sa->count;
}
