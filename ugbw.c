/*
 * ugbw.c — 单位增益带宽测量模块 (实现)
 *
 * 单路 ADC 采集: ADC1 采运放输出, 低频点自参考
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
extern uint16_t         gADC0Buf[ADC_BUF_SIZE];  /* DMA 配地址需要, 数据不使用 */
extern uint16_t         gADC1Buf[ADC_BUF_SIZE];
extern volatile uint8_t gADCDone;

/* ================================================================
 *  内部类型: 扫频频点
 * ================================================================ */
typedef struct {
    uint32_t freq;      /* DDS 实际输出频率 Hz */
    uint32_t load;      /* TIMER LOAD 值       */
} FreqPoint_t;

/* ---- 模块级状态 ---- */
static FreqPoint_t gFreqTable[UGBW_N_POINTS];
static uint8_t     gTableReady = 0;

/* ================================================================
 *  定时器采样率控制
 *  fs = TIMER_CLK_HZ / (load + 1)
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
 *  fs      = TIMER_CLK / (load + 1)
 *  k       = round(f_sig / fs)
 *  f_alias = |f_sig - k × fs|
 * ================================================================ */
static float ugbw_computeAlias(float f_sig, uint32_t load)
{
    float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
    int   k  = (int)roundf(f_sig / fs);
    return fabsf(f_sig - (float)k * fs);
}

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
 *  f <  50k: fs = 25 × f      (过采样)
 *  f ≥ 50k: Ts = 1.1 × T    (欠采样)
 *  混叠不佳时微调频率或 LOAD
 * ================================================================ */
static void ugbw_genFreqTable(void)
{
    float ratio = powf((float)UGBW_FREQ_MAX / (float)UGBW_FREQ_MIN,
                       1.0f / (float)(UGBW_N_POINTS - 1));

    for (int i = 0; i < UGBW_N_POINTS; i++) {
        float    f_ideal = (float)UGBW_FREQ_MIN * powf(ratio, (float)i);
        float    f_use   = f_ideal;
        uint32_t load;

        if (f_ideal < (float)UGBW_FREQ_THRESH) {
            /* 过采样: fs = 25 × f */
            float fs_target = 25.0f * f_ideal;
            int   L         = (int)roundf((float)TIMER_CLK_HZ / fs_target) - 1;
            if (L < 0) L = 0;
            load = (uint32_t)L;
        } else {
            /* 欠采样: Ts = 1.1×T → fs = f/1.1 → L = round(4.4M/f) - 1 */
            int L0 = (int)roundf(4.4e6f / f_ideal) - 1;
            if (L0 < 0) L0 = 0;
            if (L0 > 65535) L0 = 65535;

            int   bestL = -1;
            float bestF = f_ideal;

            for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                int Lt = L0 + dL;
                if (Lt < 0 || Lt > 65535) continue;
                if (ugbw_aliasOk(f_ideal, (uint32_t)Lt)) {
                    bestL = Lt;
                    bestF = f_ideal;
                }
            }

            if (bestL < 0) {
                float offsets[] = { 1.005f, 0.995f, 1.01f, 0.99f,
                                    1.015f, 0.985f };
                int nOff = sizeof(offsets) / sizeof(offsets[0]);
                for (int oi = 0; oi < nOff && bestL < 0; oi++) {
                    float ft = f_ideal * offsets[oi];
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

            if (bestL < 0) { bestL = L0; bestF = f_ideal; }
            load = (uint32_t)bestL;
            f_use = bestF;
        }

        gFreqTable[i].freq = (uint32_t)(f_use + 0.5f);
        gFreqTable[i].load = load;
    }

    gTableReady = 1;
}

/* ================================================================
 *  单次 DMA 采集 (仅 ADC1)
 * ================================================================ */
static void ugbw_doAcquisition(void)
{
    gADCDone = 0;

    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);

    while (gADCDone != 0x03) {
        __WFE();
    }

    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_disableChannel(DMA, DMA_CH1_CHAN_ID);

    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)gADC0Buf);
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)gADC1Buf);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_BUF_SIZE);
    DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, ADC_BUF_SIZE);
}

/* ================================================================
 *  主测量入口 (单路, ADC1 采运放输出)
 * ================================================================ */
void UGBW_Measure(UGBW_Result_t *result)
{
    if (!gTableReady) {
        ugbw_genFreqTable();
    }
    memset(result, 0, sizeof(*result));

    /* ---- 1. 参考幅值 @ 最低频点 ---- */
    Freq_convert((float)gFreqTable[0].freq);
    AD9910_Delay_ms(2);

    ugbw_setTimerPeriod(gFreqTable[0].load);
    AD9910_Delay_ms(1);

    /* 首次丢弃, 等待 DDS 和采样率稳定 */
    ugbw_doAcquisition();

    /* 3 次取均值作为基准 Vpp */
    float vpp_ref = 0.0f;
    {
        float sum = 0.0f;
        int   n   = 0;
        for (int a = 0; a < 3; a++) {
            ugbw_doAcquisition();
            VMeasResult_t r = VMeas_measure(gADC1Buf, ADC_BUF_SIZE,
                                            VREF, ADC_BITS);
            if (r.vpp > 0) {
                sum += (float)r.vpp;
                n++;
            }
        }
        if (n == 0) { return; }
        vpp_ref = sum / (float)n;
    }

    /* ---- 2. 扫频 ---- */
    float    prev_gain_norm = 1.0f;
    uint32_t prev_freq      = gFreqTable[0].freq;

    for (int i = 1; i < UGBW_N_POINTS; i++) {
        Freq_convert((float)gFreqTable[i].freq);
        AD9910_Delay_ms(1);

        ugbw_setTimerPeriod(gFreqTable[i].load);
        AD9910_Delay_ms(1);

        /* 首次丢弃, 第二次测量 */
        ugbw_doAcquisition();
        ugbw_doAcquisition();

        VMeasResult_t r = VMeas_measure(gADC1Buf, ADC_BUF_SIZE,
                                        VREF, ADC_BITS);

        float gain_norm;
        if (r.vpp > 0 && vpp_ref > 1.0f) {
            gain_norm = (float)r.vpp / vpp_ref;
        } else {
            gain_norm = prev_gain_norm;
        }

        result->n_measured = (uint32_t)(i + 1);

        /* ---- -3dB 穿越检测 ---- */
        if (gain_norm < 0.707f) {
            result->f_lo    = prev_freq;
            result->f_hi    = gFreqTable[i].freq;
            result->gain_lo = prev_gain_norm;
            result->gain_hi = gain_norm;

            if (gain_norm < prev_gain_norm) {
                float t = (0.707f - prev_gain_norm)
                        / (gain_norm - prev_gain_norm);
                result->f_ugbw = (float)prev_freq
                               + t * (float)(gFreqTable[i].freq - prev_freq);
            } else {
                result->f_ugbw = (float)prev_freq;
            }
            return;
        }

        prev_gain_norm = gain_norm;
        prev_freq      = gFreqTable[i].freq;
    }
}

/* ================================================================
 *  恢复默认采样率: LOAD=39 → fs=4M/40=100kHz
 * ================================================================ */
void UGBW_RestoreSampleRate(void)
{
    DL_TimerA_TimerConfig cfg;
    cfg.period     = 39U;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}
