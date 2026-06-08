/*
 * vmeas.c — 电压幅度测量模块实现
 *
 * 算法: 直接 Vpp = Vmax - Vmin
 *
 * 为什么不加平滑/去噪?
 *   - AD9910 输出是纯净 DDS 正弦，经过运放后噪声极低
 *   - 12-bit ADC + 1024 点采样，统计上必然抓到真实的 max/min
 *   - 任何"去尖峰"算法都可能削掉三角波的顶点，引入误差
 *
 * 为什么 GND 参考点是 (max+min)/2?
 *   - 交流耦合时就是直流偏置
 *   - 直流耦合时，运放输出以 Vcc/2 为参考，这也是直流工作点
 *   - 这个值可以用来诊断运放是否偏置正常
 */

#include "vmeas.h"

VMeasResult_t VMeas_measure(const uint16_t *buf, int n,
                            float vRef, uint8_t adcBits)
{
    VMeasResult_t result;
    uint16_t vmin = 0xFFFF;
    uint16_t vmax = 0;

    for (int i = 0; i < n; i++) {
        uint16_t v = buf[i];
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }

    result.vpp  = vmax - vmin;
    result.vmax = vmax;
    result.vmin = vmin;
    result.vdc  = (uint16_t)((uint32_t)(vmax + vmin) / 2);

    /* 电压换算 */
    float vPerLSB = vRef / (float)(1UL << adcBits);
    result.vpp_v = result.vpp  * vPerLSB;
    result.vdc_v = result.vdc  * vPerLSB;

    return result;
}

uint16_t VMeas_vppFast(const uint16_t *buf, int n)
{
    uint16_t vmin = 0xFFFF;
    uint16_t vmax = 0;

    for (int i = 0; i < n; i++) {
        uint16_t v = buf[i];
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }

    return vmax - vmin;
}
