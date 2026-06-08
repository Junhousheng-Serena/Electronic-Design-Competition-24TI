/*
 * static_pwr.h — 静态功耗测量 (基于DMA数据)
 *
 * ADC0 CH2 (PA25) ← 仪表运放 → ICC+
 * ADC1 CH2 (PA17) ← 仪表运放 → ICC-
 *
 * 测法:
 *   运放无信号输入, AD9910 输出调为0
 *   DMA 照常跑, vmeas 返回的 vdc 即直流均值
 *   vdc → 换算电压 → 除增益/取样电阻 → ICC
 *   P_static = VCC+ × ICC+ + VEE- × ICC-
 */

#ifndef STATIC_PWR_H
#define STATIC_PWR_H

#include <stdint.h>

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

#endif /* STATIC_PWR_H */
