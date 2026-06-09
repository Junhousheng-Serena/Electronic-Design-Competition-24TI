/*
 * ugbw.c — 单位增益带宽测量模块 (实现)
 */

#include "ugbw.h"
#include "ti_msp_dl_config.h"
#include "vmeas.h"
#include "AD9910.h"
#include <math.h>
#include <string.h>

/* ---- 常量 ---- */
#define ADC_BUF_SIZE     1024
#define TIMER_CLK_HZ     4000000UL
#define VREF             3.3f
#define ADC_BITS         12

/* ---- 外部引用 ---- */
extern uint16_t        gADC0Buf[ADC_BUF_SIZE];
extern uint16_t        gADC1Buf[ADC_BUF_SIZE];
extern volatile uint8_t gADCDone;

/* ================================================================
 *  内部类型: 扫频频点
 * ================================================================ */
typedef struct {
    uint32_t freq;      /* DDS 实际输出频率 Hz (可能与理想对数频率不同) */
    uint32_t load;      /* TIMER LOAD 值, 产生对应采样率              */
} FreqPoint_t;

/* ---- 模块级状态 ---- */
static FreqPoint_t gFreqTable[UGBW_N_POINTS];
static uint8_t     gTableReady = 0;

/* ================================================================
 *  定时器采样率控制
 *
 *  fs = TIMER_CLK_HZ / (load + 1)
 *  直接写 LOAD 寄存器, 不触发事件重配
 * ================================================================ */
static void ugbw_setTimerPeriod(uint32_t period)
{
    DL_TimerA_TimerConfig cfg;
    cfg.period     = period;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}

/* ================================================================
 *  混叠计算
 *
 *  fs     = TIMER_CLK / (load + 1)
 *  k      = round(f_sig / fs)
 *  f_alias = |f_sig - k × fs|   (自动折叠到 [0, fs/2])
 *
 *  返回混叠频率 Hz
 * ================================================================ */
static float ugbw_computeAlias(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    int   k  = (int)roundf(f_sig / fs);
    float fa = fabsf(f_sig - (float)k * fs);
    return fa;
}

/*
 * 判断 alias 是否在可用范围:
 *   1. alias > UGBW_ALIAS_MIN    (足够多的混叠周期可做插值)
 *   2. alias < fs/2 - MARGIN     (不靠Nyquist太近)
 */
static int ugbw_aliasOk(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    float fa = ugbw_computeAlias(f_sig, load);
    if (fa < UGBW_ALIAS_MIN) return 0;
    if (fa > fs * 0.5f - UGBW_ALIAS_MARGIN) return 0;
    return 1;
}

/* ================================================================
 *  频率表生成
 *
 *  1. 对数步进生成理想频率
 *  2. f < 50k: fs = 25 × f, 无混叠问题
 *  3. f ≥ 50k: 目标 LOAD = round(4.4M/f) - 1, 检查 alias
 *     若 alias 不佳: 尝试 ±2 的相邻 LOAD
 *     若仍不佳: 微调信号频率 ±0.5%～±1.5%
 *=============================================================== */
static void ugbw_genFreqTable(void)
{
    float ratio = powf((float)UGBW_FREQ_MAX / (float)UGBW_FREQ_MIN,
                       1.0f / (float)(UGBW_N_POINTS - 1));

    for (int i = 0; i < UGBW_N_POINTS; i++) {
        float    f_ideal = (float)UGBW_FREQ_MIN * powf(ratio, (float)i);
        float    f_use   = f_ideal;
        uint32_t load;

        if (f_ideal < (float)UGBW_FREQ_THRESH) {
            /* ---- 过采样区间: fs = 25 × f ---- */
            float fs_target = 25.0f * f_ideal;
            int   L         = (int)roundf((float)TIMER_CLK_HZ / fs_target) - 1;
            if (L < 0) L = 0;
            load = (uint32_t)L;
            /* 过采样下混叠频率 = f_sig 本身, 始终可用 */
        } else {
            /* ---- 欠采样区间: Ts = 1.1 × T → fs = f / 1.1 ---- */
            /* target L = round(4M * 1.1 / f) - 1 = round(4.4M / f) - 1 */
            int L0 = (int)roundf(4.4e6f / f_ideal) - 1;
            if (L0 < 0) L0 = 0;
            if (L0 > 65535) L0 = 65535;

            int   bestL = -1;
            float bestF = f_ideal;

            /* 尝试理想 LOAD 及 ±2 邻居 */
            for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                int Lt = L0 + dL;
                if (Lt < 0 || Lt > 65535) continue;
                if (ugbw_aliasOk(f_ideal, (uint32_t)Lt)) {
                    bestL = Lt;
                    bestF = f_ideal;
                }
            }

            /* 若理想频率无合适 LOAD, 微调频率 (±0.5%, ±1%, ±1.5%) */
            if (bestL < 0) {
                float offsets[] = { 1.005f, 0.995f, 1.01f, 0.99f,
                                    1.015f, 0.985f };
                int nOff = sizeof(offsets) / sizeof(offsets[0]);
                for (int oi = 0; oi < nOff && bestL < 0; oi++) {
                    float ft = f_ideal * offsets[oi];
                    /* 不允许调出扫频范围 */
                    if (ft < (float)UGBW_FREQ_MIN || ft > (float)UGBW_FREQ_MAX)
                        continue;
                    for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                        int Lt = L0 + dL;
                        if (Lt < 0 || Lt > 65535) continue;
                        if (ugbw_aliasOk(ft, (uint32_t)Lt)) {
                            bestL = Lt;
                            bestF = ft;
                        }
                    }
                }
            }

            /* 最终回退: 接受 L0 (alias 可能不太理想, 但至少不是 0) */
            if (bestL < 0) {
                bestL = L0;
                bestF = f_ideal;
            }

            load = (uint32_t)bestL;
            f_use = bestF;
        }

        gFreqTable[i].freq = (uint32_t)(f_use + 0.5f);
        gFreqTable[i].load = load;
    }

    gTableReady = 1;
}

/* ================================================================
 *  单次 DMA 采集
 *
 *  复用主循环的 gADC0Buf / gADC1Buf 和 gADCDone 标志
 *  采集完成后自动重配 DMA 准备下次触发
 * ================================================================ */
static void ugbw_doAcquisition(void)
{
    gADCDone = 0;

    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);

    while (gADCDone != 0x03) {
        __WFE();
    }

    /* 重配 DMA 准备下次 */
    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_disableChannel(DMA, DMA_CH1_CHAN_ID);

    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)gADC0Buf);
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)gADC1Buf);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_BUF_SIZE);
    DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, ADC_BUF_SIZE);
}

/* ================================================================
 *  主测量入口
 * ================================================================ */
void UGBW_Measure(UGBW_Result_t *result)
{
    /* ---- 1. 初始化 ---- */
    if (!gTableReady) {
        ugbw_genFreqTable();
    }
    memset(result, 0, sizeof(*result));

    /* ---- 2. 参考增益测量 @ 最低频点 ---- */
    Freq_convert((float)gFreqTable[0].freq);
    AD9910_Delay_ms(2);

    ugbw_setTimerPeriod(gFreqTable[0].load);
    AD9910_Delay_ms(1);

    /* 首次丢弃 (DDS 切频后稳定) */
    ugbw_doAcquisition();

    /* 3 次采集取均值作为参考增益 */
    float gain_ref = 0.0f;
    {
        float sum = 0.0f;
        int   n   = 0;
        for (int a = 0; a < 3; a++) {
            ugbw_doAcquisition();
            VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE,
                                             VREF, ADC_BITS);
            VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE,
                                             VREF, ADC_BITS);
            if (r0.vpp > 0 && r1.vpp > 0) {
                sum += (float)r1.vpp / (float)r0.vpp;
                n++;
            }
        }
        if (n == 0) {
            /* 未检测到信号: UGBW_Result_t 已清零, 直接返回 */
            return;
        }
        gain_ref = sum / (float)n;
    }

    /* ---- 3. 扫频 ---- */
    float    prev_gain_norm = 1.0f;
    uint32_t prev_freq      = gFreqTable[0].freq;

    for (int i = 1; i < UGBW_N_POINTS; i++) {
        /* 切 DDS 频率 */
        Freq_convert((float)gFreqTable[i].freq);
        AD9910_Delay_ms(1);

        /* 切采样率 */
        ugbw_setTimerPeriod(gFreqTable[i].load);
        AD9910_Delay_ms(1);

        /* 第一次丢弃 (切频+切采样率后的稳定) */
        ugbw_doAcquisition();
        /* 第二次用于测量 */
        ugbw_doAcquisition();

        VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE,
                                         VREF, ADC_BITS);
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE,
                                         VREF, ADC_BITS);

        /* 计算归一化增益 */
        float gain_norm;
        if (r0.vpp > 0 && gain_ref > 0.0f) {
            gain_norm = ((float)r1.vpp / (float)r0.vpp) / gain_ref;
        } else {
            /* 信号丢失, 维持前一点增益 (避免误判 -3dB) */
            gain_norm = prev_gain_norm;
        }

        result->n_measured = (uint32_t)(i + 1);

        /* ---- 检查 -3dB 穿越 ---- */
        if (gain_norm < 0.707f) {
            result->f_lo    = prev_freq;
            result->f_hi    = gFreqTable[i].freq;
            result->gain_lo = prev_gain_norm;
            result->gain_hi = gain_norm;

            if (gain_norm < prev_gain_norm) {
                /* 正常衰减: 线性插值 */
                float t = (0.707f - prev_gain_norm)
                        / (gain_norm - prev_gain_norm);
                result->f_ugbw = (float)prev_freq
                               + t * (float)(gFreqTable[i].freq - prev_freq);
            } else {
                /* 异常: 增益不降反升, 直接取前一点频率 */
                result->f_ugbw = (float)prev_freq;
            }
            return;
        }

        prev_gain_norm = gain_norm;
        prev_freq      = gFreqTable[i].freq;
    }

    /* -3dB 未在扫频范围内出现 → f_ugbw 保持 0 */
}

/* ================================================================
 *  恢复默认采样率
 *  LOAD=39 → fs=4M/40=100kHz
 * ================================================================ */
void UGBW_RestoreSampleRate(void)
{
    DL_TimerA_TimerConfig cfg;
    cfg.period     = 39U;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}
