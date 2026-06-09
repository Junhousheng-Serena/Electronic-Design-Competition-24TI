/*
 * ugbw.h — 单位增益带宽测量模块
 *
 * 测量原理:
 *   运放接成单位增益(跟随器), AD9910 输出 200mVpp 正弦波
 *   ADC0 直采 DDS 输出作参考, ADC1 采运放输出
 *   双通道比值法: gain = Vpp_CH1 / Vpp_CH0, 低频归一化
 *   对数扫频 10k~2M, 找到 gain 降至 0.707 的第一个频点
 *   线性插值精确定位 -3dB 频率点
 *
 * 采样策略 (动态):
 *   f_sig < 50kHz  → fs = 25 × f_sig  (过采样, 保证波形细节)
 *   f_sig ≥ 50kHz  → Ts = 1.1 × T_sig  (欠采样, 避免混叠到 DC)
 *
 * 混叠规避:
 *   频率表生成时自动检查 alias 品质, 必要时微调信号频率或 LOAD
 */

#ifndef UGBW_H
#define UGBW_H

#include <stdint.h>

/* ---- 扫频范围 ---- */
#define UGBW_FREQ_MIN       10000UL     /* 起始频率 Hz   */
#define UGBW_FREQ_MAX       2000000UL   /* 终止频率 Hz   */
#define UGBW_FREQ_THRESH    50000UL     /* 过采样/欠采样切换阈值 */
#define UGBW_N_POINTS       30          /* 扫频频点数    */

/* ---- 混叠品质判据 ---- */
#define UGBW_ALIAS_MIN      3000.0f     /* alias 至少 3kHz, 保证足够的混叠周期数 */
#define UGBW_ALIAS_MARGIN   2000.0f     /* alias 距 fs/2 至少 2kHz            */

/* ---- 测量结果 ---- */
typedef struct {
    float    f_ugbw;         /* 单位增益带宽 Hz, 0 表示未找到 */
    uint32_t f_lo;           /* -3dB 点左侧频率 Hz  */
    uint32_t f_hi;           /* -3dB 点右侧频率 Hz  */
    float    gain_lo;        /* f_lo 处归一化增益 (≥0.707) */
    float    gain_hi;        /* f_hi 处归一化增益 (<0.707) */
    uint32_t n_measured;     /* 实际测量的频点数   */
} UGBW_Result_t;

/*
 * 执行一次完整的 UGBW 扫频测量
 *
 * 前置条件:
 *   - ADC DMA 已初始化 (SYSCFG_DL_init 已调用)
 *   - AD9910 已初始化 (Init_ad9910 已调用)
 *   - 运放已接成单位增益配置
 *
 * 过程:
 *   1. 生成对数步进频率表 (含混叠规避)
 *   2. 在最低频点测量参考增益 gain_ref
 *   3. 逐频点扫频, 动态切换 DDS 频率和 ADC 采样率
 *   4. 找到第一个 gain_norm < 0.707 的点, 线性插值
 *
 * 副作用:
 *   - 修改 TIMER LOAD 值 (采样率), 调用后需恢复
 *   - 修改 AD9910 频率
 *   - 使用 gADC0Buf / gADC1Buf (会覆盖 DMA 缓冲内容)
 */
void UGBW_Measure(UGBW_Result_t *result);

/*
 * 恢复默认采样率 (TIMER LOAD=39 → fs=100kHz)
 * UGBW_Measure 会动态修改采样率, 调用此函数恢复到主循环默认值
 */
void UGBW_RestoreSampleRate(void);

#endif /* UGBW_H */
