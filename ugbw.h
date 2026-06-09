/*
 * ugbw.h — 单位增益带宽测量模块
 *
 * 单路 ADC1 采运放输出, 低频点自参考
 * 扫频 10k~2M, 动态采样率避免混叠
 */

#ifndef UGBW_H
#define UGBW_H

#include <stdint.h>

/* ---- 扫频范围 ---- */
#define UGBW_FREQ_MIN       10000UL
#define UGBW_FREQ_MAX       2000000UL
#define UGBW_FREQ_THRESH    50000UL
#define UGBW_N_POINTS        30

/* ---- 混叠判据 ---- */
#define UGBW_ALIAS_MIN      3000.0f
#define UGBW_ALIAS_MARGIN   2000.0f

/* ---- 每个频点的测量快照 (CCS debug 直接观察) ---- */
typedef struct {
    uint32_t freq;          /* DDS 频率 Hz     */
    uint32_t load;          /* Timer LOAD 值   */
    uint32_t fs_hz;         /* 实际采样率 Hz   */
    uint32_t alias_hz;      /* 混叠频率 Hz     */
    uint32_t vpp;           /* ADC1 测到 Vpp (LSB) */
    float    gain_norm;     /* 归一化增益        */
} UGBW_PointSnap_t;

/* ---- 最终结果 ---- */
typedef struct {
    float    f_ugbw;
    uint32_t f_lo;
    uint32_t f_hi;
    float    gain_lo;
    float    gain_hi;
    uint32_t n_measured;
} UGBW_Result_t;

/* CCS Debug 视图: 观察 gUGBW_Snap[0..29] 看每个频点 */
extern volatile UGBW_PointSnap_t gUGBW_Snap[UGBW_N_POINTS];
extern volatile uint8_t          gUGBW_SnapCount;

void UGBW_Measure(UGBW_Result_t *result);
void UGBW_RestoreSampleRate(void);

#endif /* UGBW_H */
