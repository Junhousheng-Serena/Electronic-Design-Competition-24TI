/*
 * vmeas.h — 电压幅度测量模块
 *
 * 算法: 抛物线插值峰顶 + 全样本均值求 DC + 8次滑动平均
 *
 * 设计原则:
 *   - 所有平均在 LSB 整数域完成，最后一次性换算为伏特
 *   - LSB→V 是线性映射 V = LSB × Vref/2^bits，整数域平均 = 电压域平均
 *   - 不依赖波形形状假设（不区分正弦/三角/过渡态）
 *
 * 抛物线插值:
 *   - 找到极值点 y1 及左右邻居 y0, y2
 *   - 抛物线顶点 = y1 - (y2-y0)² / (8·(y0+y2-2y1))
 *   - 恢复采样点之间未直接采到的真实峰/谷位置
 */

#ifndef VMEAS_H
#define VMEAS_H

#include <stdint.h>

/* ---- 噪声门限 ---- */
#define VMEAS_NOISE_FLOOR_LSB  8   /* 原始 Vpp < 8 LSB 视为无信号, 约 6.4mV @3.3V/12bit */

/* ---- 单次测量结果 ---- */
typedef struct {
    uint16_t vpp;       /* 峰峰值   (LSB, 插值后, 低于门限则为0) */
    uint16_t vmax;      /* 峰值     (LSB, 插值后)               */
    uint16_t vmin;      /* 谷值     (LSB, 插值后)               */
    uint16_t vdc;       /* 直流偏置 (全样本均值)                 */
    float    vpp_v;     /* 峰峰值   (V)                         */
    float    vdc_v;     /* 直流偏置 (V)                         */
} VMeasResult_t;

/* ---- 滑动平均 ---- */
#define VMEAS_AVG_WINDOW 8

/*
 * VMeasAvg_t
 *
 * 用法:
 *   // 每个通道一个平均器
 *   VMeasAvg_t avg0, avg1;
 *   VMeasAvg_Init(&avg0, 3.3f, 12);
 *   VMeasAvg_Init(&avg1, 3.3f, 12);
 *
 *   while (1) {
 *       VMeasResult_t raw0 = VMeas_measure(buf0, 1024, 3.3f, 12);
 *       VMeasResult_t out0;
 *       VMeasAvg_Update(&avg0, &raw0, &out0);
 *       // out0.vpp 即最近 8 次 Vpp 的 LSB 均值
 *       // out0.vpp_v 为对应电压
 *   }
 */
typedef struct {
    VMeasResult_t history[VMEAS_AVG_WINDOW];
    uint8_t count;
    uint8_t idx;
    float   vRef;       /* 存下来用于最后一次性换算 */
    uint8_t adcBits;
} VMeasAvg_t;

void VMeasAvg_Init  (VMeasAvg_t *avg, float vRef, uint8_t adcBits);
void VMeasAvg_Update(VMeasAvg_t *avg, const VMeasResult_t *raw,
                     VMeasResult_t *out);

/* ---- 单次测量 ---- */

VMeasResult_t VMeas_measure(const uint16_t *buf, int n,
                            float vRef, uint8_t adcBits);

uint16_t VMeas_vppFast(const uint16_t *buf, int n);

float VMeas_toVoltage(uint16_t lsb, float vRef, uint8_t adcBits);

#endif /* VMEAS_H */
