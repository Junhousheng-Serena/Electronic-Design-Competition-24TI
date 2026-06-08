/*
 * vmeas.h — 电压幅度测量模块（Vpp 法）
 *
 * 设计原则:
 *   - 只用时域 Vpp (max - min)，不做任何波形形状假设
 *   - 正弦、三角波、过渡波形均适用
 *   - 不依赖 RMS，避免正弦↔三角波转换系数差异引入误差
 */

#ifndef VMEAS_H
#define VMEAS_H

#include <stdint.h>

/* ---- 测量结果 ---- */
typedef struct {
    uint16_t vpp;       /* 峰峰值 (LSB)               */
    uint16_t vmax;      /* 最大值 (LSB)               */
    uint16_t vmin;      /* 最小值 (LSB)               */
    uint16_t vdc;       /* 直流偏置 = (max+min)/2     */
    float    vpp_v;     /* 峰峰值 (V)                 */
    float    vdc_v;     /* 直流偏置 (V)               */
} VMeasResult_t;

/*
 * 幅度测量（时域 Vpp 法）
 *   buf    : 采样数据缓冲区
 *   n      : 采样点数
 *   vRef   : ADC 参考电压 (V)，如 3.3
 *   adcBits: ADC 分辨率，如 12
 *
 * 返回值  : VMeasResult_t, 同时包含 LSB 和伏特值
 *
 * 注: 对纯净 DDS 信号，直接用 max/min 求 Vpp 足够精确。
 *     不做 RMS 换算 —— 原因见头文件顶部说明。
 */
VMeasResult_t VMeas_measure(const uint16_t *buf, int n,
                            float vRef, uint8_t adcBits);

/*
 * 快速版：只返回 Vpp (LSB)，不做电压换算
 *   用于扫频循环中只需比较 Vpp 的场合，省去浮点运算
 */
uint16_t VMeas_vppFast(const uint16_t *buf, int n);

#endif /* VMEAS_H */
