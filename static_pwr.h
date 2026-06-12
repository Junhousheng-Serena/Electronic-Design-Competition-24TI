/*
 * static_pwr.h — 静态功耗测量 (基于DMA数据) + 滑动平均
 *
 * ADC0 CH2 (PA25) ← 仪表运放 → ICC+
 *
 * 测法:
 *   运放无信号输入, AD9910 输出调为0
 *   DMA 照常跑, vmeas 返回的 vdc 即直流均值
 *   vdc → 换算电压 → 除增益/取样电阻 → ICC
 *   P_static = VCC × ICC × 2
 */

#ifndef STATIC_PWR_H
#define STATIC_PWR_H

#include <stdint.h>

/* ---- 静态功耗换算 ---- */

/*
 * 从 DC 均值换算静态电流
 *   vdcLSB  : 全样本均值 (来自 vmeas.vdc)
 *   rShunt  : 取样电阻 (Ω)
 *   gain    : 仪表运放增益
 *   vRef    : ADC 参考电压 (V)
 *   adcBits : ADC 分辨率
 *   返回    : ICC, 单位 μA
 */
uint32_t StaticPwr_LSBtoIcc(uint16_t vdcLSB, float rShunt, float gain,
                            float vRef, uint8_t adcBits);

uint32_t StaticPwr_computePower(uint32_t icc_uA, float vSupply);

/* ---- 通用滑动平均 ---- */

#define SLAVG_WINDOW  8

typedef struct {
    uint32_t history[SLAVG_WINDOW];
    uint8_t  count;
    uint8_t  idx;
} SlidingAvg_t;

/* 初始化平均器 */
void SlidingAvg_Init(SlidingAvg_t *sa);

/* 喂入新值, 返回当前窗口均值 */
uint32_t SlidingAvg_Update(SlidingAvg_t *sa, uint32_t value);

#endif /* STATIC_PWR_H */

