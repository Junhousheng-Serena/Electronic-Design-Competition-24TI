/*
 * slewrate.c — 过零点斜率法测压摆率
 *
 * 算法:
 *   1. 找到所有上升沿过零点 (buf[i-1] < dc <= buf[i])
 *   2. 每个过零点附近取 4 个采样点:
 *        i-2, i-1  (DC 以下)
 *        i,   i+1  (DC 以上)
 *      x 值相对于过零点的位置: -1.5, -0.5, +0.5, +1.5
 *      Σx² = 2.25+0.25+0.25+2.25 = 5.0
 *   3. 最小二乘斜率 k = Σ(xj × yj) / Σ(xj²)
 *      = (-3×y[i-2] - y[i-1] + y[i] + 3×y[i+1]) / 10
 *   4. 多个过零点取平均
 *   5. 换算为 V/μs × 100
 *
 * 为什么 4 点而非 5 点:
 *   - 4 点对称于过零点 (两边各 2 点)
 *   - 避免混入远离过零点的采样, 那里斜率已开始弯曲
 */

#include "slewrate.h"

/* ================================================================
 *  过零点斜率 (LSB/采样间隔 × 1000)
 * ================================================================ */
uint32_t SlewRate_zeroCrossSlope(const uint16_t *buf, int n, uint16_t dc)
{
    int32_t sumSlope_x1000 = 0;
    int     count          = 0;

    /*
     * 扫描所有可能的上升沿过零点
     * i 从 2 开始, i-2 才有效; i+1 < n
     *
     *          y[-2]     y[-1]      y[0]     y[1]
     *           ↓         ↓          ↓        ↓
     * 索引:   i-2       i-1         i      i+1
     *         DC以下    DC以下     DC以上  DC以上
     *  x:     -1.5      -0.5       0.5     1.5
     * 2x:      -3        -1         1       3
     *
     * k = Σ(2xj × yj) / Σ(2xj)² × 2   (乘 2 消分母)
     *   = (-3y0 - y1 + y2 + 3y3) / (9+1+1+9) × 2
     *   = (-3y0 - y1 + y2 + 3y3) / 20 × 2
     *   = (-3y0 - y1 + y2 + 3y3) / 10
     *
     * 即 numerator = -3×buf[i-2] - buf[i-1] + buf[i] + 3×buf[i+1]
     * (dc 在减法中抵消, 因为 Σxj = 0)
     */
    for (int i = 2; i < n - 1; i++) {
        if (buf[i - 1] < dc && buf[i] >= dc) {
            int16_t y_m2 = (int16_t)buf[i - 2] - (int16_t)dc;
            int16_t y_m1 = (int16_t)buf[i - 1] - (int16_t)dc;
            int16_t y_p0 = (int16_t)buf[i]     - (int16_t)dc;
            int16_t y_p1 = (int16_t)buf[i + 1] - (int16_t)dc;

            int32_t num = -3 * (int32_t)y_m2
                          - 1 * (int32_t)y_m1
                          + 1 * (int32_t)y_p0
                          + 3 * (int32_t)y_p1;

            /* k = num / 10,  放大 1000 倍: k_x1000 = num * 100 */
            int32_t slope_x1000 = num * 100;

            sumSlope_x1000 += slope_x1000;
            count++;
        }
    }

    if (count == 0) return 0;

    /* 所有过零点的平均斜率（带四舍五入） */
    if (sumSlope_x1000 >= 0) {
        return (uint32_t)((sumSlope_x1000 + count / 2) / count);
    } else {
        return (uint32_t)((-sumSlope_x1000 + count / 2) / count);
    }
}

/* ================================================================
 *  斜率 → SR
 * ================================================================ */
uint32_t SlewRate_slopeToSR(uint32_t slope_x1000, uint32_t fs,
                            float vRef, uint8_t adcBits)
{
    if (slope_x1000 == 0 || fs == 0) return 0;

    /*
     * slope_LSB_per_sample = slope_x1000 / 1000
     * slope_Vps   = slope_LSB_per_sample × vPerLSB × fs
     * slope_Vμs   = slope_Vps / 1e6
     * SR_x100     = slope_Vμs × 100
     *
     * 合并: SR_x100 = slope_x1000 × vPerLSB × fs / 1e7
     */

    float vPerLSB = vRef / (float)(1UL << adcBits);
    float sr_x100 = (float)slope_x1000 * vPerLSB * (float)fs / 1e7f;

    return (uint32_t)sr_x100;
}
