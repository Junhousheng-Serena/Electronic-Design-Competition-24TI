/*
 * vmeas.c — 电压幅度测量模块
 *
 * 测量链路: 采样 → 抛物线插值(单次) → 8次滑动平均 → 电压换算
 *
 * 全部平均在 LSB 整数域完成，最后一次性 VMeas_toVoltage 换算。
 * 线性映射下 LSB域平均 ≡ 电压域平均，不引入浮点累积误差。
 */

#include "vmeas.h"

/* ================================================================
 *  抛物线插值: 用极值点及左右邻居反推真实峰/谷
 * ================================================================ */
static uint16_t interpolateExtreme(const uint16_t *buf, int n,
                                    int iExtreme, int isPeak)
{
    int i0, i1, i2;

    i1 = iExtreme;
    if (i1 <= 0) {
        i0 = i1; i1 = 1; i2 = 2;
    } else if (i1 >= n - 1) {
        i0 = n - 3; i1 = n - 2; i2 = n - 1;
    } else {
        i0 = i1 - 1;
        i2 = i1 + 1;
    }

    int16_t y0 = (int16_t)buf[i0];
    int16_t y1 = (int16_t)buf[i1];
    int16_t y2 = (int16_t)buf[i2];

    /* 抛物线: y = ax²+bx+c
     * 顶点偏移 = (y2-y0)² / (8·|y0+y2-2y1|)
     * 峰(开口向下): 顶点 = y1 + offset
     * 谷(开口向上): 顶点 = y1 - offset
     */
    int32_t N = (int32_t)y2 - (int32_t)y0;
    int32_t D = (int32_t)y0 + (int32_t)y2 - 2 * (int32_t)y1;

    if (D == 0) {
        return y1;
    }

    uint32_t N2    = (uint32_t)(N * N);
    uint32_t absD  = (uint32_t)((D > 0) ? D : -D);
    uint32_t denom = 8UL * absD;

    uint32_t correction = (N2 + denom / 2) / denom;  /* 四舍五入 */

    if (isPeak) {
        uint32_t peak = (uint32_t)y1 + correction;
        return (peak > 0xFFFFUL) ? 0xFFFF : (uint16_t)peak;
    } else {
        int32_t trough = (int32_t)y1 - (int32_t)correction;
        return (trough < 0) ? 0 : (uint16_t)trough;
    }
}

/* ================================================================
 *  电压换算 (含校准曲线可在此扩展)
 * ================================================================ */
float VMeas_toVoltage(uint16_t lsb, float vRef, uint8_t adcBits)
{
    return (float)lsb * vRef / (float)(1UL << adcBits);
}

/* ================================================================
 *  滑动平均 — 纯整数运算
 * ================================================================ */
void VMeasAvg_Init(VMeasAvg_t *avg, float vRef, uint8_t adcBits)
{
    avg->count   = 0;
    avg->idx     = 0;
    avg->vRef    = vRef;
    avg->adcBits = adcBits;
}

void VMeasAvg_Update(VMeasAvg_t *avg, const VMeasResult_t *raw,
                     VMeasResult_t *out)
{
    /* 写入环形缓冲 */
    avg->history[avg->idx] = *raw;
    avg->idx = (avg->idx + 1) % VMEAS_AVG_WINDOW;
    if (avg->count < VMEAS_AVG_WINDOW) {
        avg->count++;
    }

    /* 整数域累加 */
    uint32_t sum_vpp  = 0;
    uint32_t sum_vmax = 0;
    uint32_t sum_vmin = 0;
    uint32_t sum_vdc  = 0;

    for (uint8_t i = 0; i < avg->count; i++) {
        sum_vpp  += avg->history[i].vpp;
        sum_vmax += avg->history[i].vmax;
        sum_vmin += avg->history[i].vmin;
        sum_vdc  += avg->history[i].vdc;
    }

    uint8_t n  = avg->count;
    out->vpp  = (uint16_t)(sum_vpp  / n);
    out->vmax = (uint16_t)(sum_vmax / n);
    out->vmin = (uint16_t)(sum_vmin / n);
    out->vdc  = (uint16_t)(sum_vdc  / n);

    /* 最后一次性换算为伏特，此处是唯一浮点运算 */
    out->vpp_v = VMeas_toVoltage(out->vpp, avg->vRef, avg->adcBits);
    out->vdc_v = VMeas_toVoltage(out->vdc, avg->vRef, avg->adcBits);
}

/* ================================================================
 *  单次测量
 * ================================================================ */
VMeasResult_t VMeas_measure(const uint16_t *buf, int n,
                            float vRef, uint8_t adcBits)
{
    VMeasResult_t result;
    int      iPeak   = 0;
    int      iTrough = 0;
    uint16_t vPeak   = 0;
    uint16_t vTrough = 0xFFFF;
    uint32_t sum     = 0;

    for (int i = 0; i < n; i++) {
        uint16_t v = buf[i];
        if (v > vPeak)   { vPeak   = v; iPeak   = i; }
        if (v < vTrough) { vTrough = v; iTrough = i; }
        sum += v;
    }

    result.vdc = (uint16_t)(sum / (uint32_t)n);

    /* 原始 Vpp 低于噪声门限 → 直接归零, 不做插值 */
    if ((vPeak - vTrough) < VMEAS_NOISE_FLOOR_LSB) {
        result.vpp  = 0;
        result.vmax = vPeak;
        result.vmin = vTrough;
        result.vpp_v = 0.0f;
        result.vdc_v = VMeas_toVoltage(result.vdc, vRef, adcBits);
        return result;
    }

    result.vmax = interpolateExtreme(buf, n, iPeak,   1);
    result.vmin = interpolateExtreme(buf, n, iTrough, 0);
    result.vpp  = result.vmax - result.vmin;

    result.vpp_v = VMeas_toVoltage(result.vpp, vRef, adcBits);
    result.vdc_v = VMeas_toVoltage(result.vdc, vRef, adcBits);

    return result;
}

uint16_t VMeas_vppFast(const uint16_t *buf, int n)
{
    int      iPeak   = 0;
    int      iTrough = 0;
    uint16_t vPeak   = 0;
    uint16_t vTrough = 0xFFFF;

    for (int i = 0; i < n; i++) {
        uint16_t v = buf[i];
        if (v > vPeak)   { vPeak   = v; iPeak   = i; }
        if (v < vTrough) { vTrough = v; iTrough = i; }
    }

    /* 噪声门限 */
    if ((vPeak - vTrough) < VMEAS_NOISE_FLOOR_LSB) {
        return 0;
    }

    uint16_t peak   = interpolateExtreme(buf, n, iPeak,   1);
    uint16_t trough = interpolateExtreme(buf, n, iTrough, 0);

    return peak - trough;
}
