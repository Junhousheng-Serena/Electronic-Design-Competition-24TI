/*
 * ugbw.c — 单位增益带宽测量模块 (实现)
 */

#include "ugbw.h"
#include "ti_msp_dl_config.h"
#include "vmeas.h"
#include "AD9910.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---- 常量 ---- */
#define ADC_BUF_SIZE     1024
#define TIMER_CLK_HZ     4000000UL
#define VREF             3.3f
#define ADC_BITS         12

/* ---- 外部引用 ---- */
extern uint16_t          gADC0Buf[ADC_BUF_SIZE];
extern uint16_t          gADC1Buf[ADC_BUF_SIZE];
extern volatile uint8_t  gADCDone;

/* ---- 全局诊断快照: CCS Debug → Expressions 窗口添加 gUGBW_Snap ---- */
volatile UGBW_PointSnap_t gUGBW_Snap[UGBW_N_POINTS];
volatile uint8_t          gUGBW_SnapCount;

/* ---- 诊断串口打印开关 ---- */
#define UGBW_DIAG_UART  1   /* 设为 0 可关闭串口诊断输出 */

/* ---- 模块级状态 ---- */
typedef struct {
    uint32_t freq;
    uint32_t load;
} FreqPoint_t;

static FreqPoint_t  gFreqTable[UGBW_N_POINTS];
static uint8_t      gTableReady = 0;

/* ---- UART 输出 (直接使用 DL_UART, 避免 extern main.c 的 static 函数) ---- */
#if UGBW_DIAG_UART
static void UART_puts(const char *s)
{
    while (*s) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*s++));
    }
}

static void UART_snapshot(int idx, const UGBW_PointSnap_t *p)
{
    char b[80];
    sprintf(b, " #%2d: f=%6luHz L=%3lu fs=%5luHz  a=%5luHz  Vpp=%4luLSB  g=%.4f\r\n",
            idx,
            (unsigned long)p->freq, (unsigned long)p->load,
            (unsigned long)p->fs_hz, (unsigned long)p->alias_hz,
            (unsigned long)p->vpp, (double)p->gain_norm);
    UART_puts(b);
}
#else
#define UART_puts(s)       ((void)0)
#define UART_snapshot(i,p) ((void)0)
#endif

/* ================================================================
 *  定时器采样率控制
 *  关键: 结构体必须全量初始化为 0, 避免未初始化字段带入垃圾值
 * ================================================================ */
static void ugbw_setTimerPeriod(uint32_t period)
{
    /* 先停, 再配置, 避免运行中重配置导致的毛刺 */
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};   /* 全零初始化, 关键! */
    cfg.period     = period;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}

/* ================================================================
 *  混叠计算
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
            /* 欠采样: Ts = 1.1×T → fs ≈ f/1.1 */
            int L0 = (int)roundf(4.4e6f / f_ideal) - 1;
            if (L0 < 0) L0 = 0;
            if (L0 > 65535) L0 = 65535;

            int   bestL = -1;
            float bestF = f_ideal;

            for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                int Lt = L0 + dL;
                if (Lt < 0 || Lt > 65535) continue;
                if (ugbw_aliasOk(f_ideal, (uint32_t)Lt)) {
                    bestL = Lt; bestF = f_ideal;
                }
            }

            if (bestL < 0) {
                float offsets[] = {1.005f,0.995f,1.01f,0.99f,1.015f,0.985f};
                int nOff = sizeof(offsets)/sizeof(offsets[0]);
                for (int oi = 0; oi < nOff && bestL < 0; oi++) {
                    float ft = f_ideal * offsets[oi];
                    if (ft < (float)UGBW_FREQ_MIN || ft > (float)UGBW_FREQ_MAX)
                        continue;
                    for (int dL = -2; dL <= 2 && bestL < 0; dL++) {
                        int Lt = L0 + dL;
                        if (Lt < 0 || Lt > 65535) continue;
                        if (ugbw_aliasOk(ft, (uint32_t)Lt)) {
                            bestL = Lt; bestF = ft;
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
 *  DMA 采集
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
 *  主测量入口
 * ================================================================ */
void UGBW_Measure(UGBW_Result_t *result)
{
    if (!gTableReady) { ugbw_genFreqTable(); }
    memset(result, 0, sizeof(*result));
    memset((void *)gUGBW_Snap, 0, sizeof(gUGBW_Snap));
    gUGBW_SnapCount = 0;

#if UGBW_DIAG_UART
    UART_puts("\r\n--- UGBW Sweep Start ---\r\n");
#endif

    /* ---- 1. 参考幅值 @ 最低频点 ---- */
    Freq_convert((float)gFreqTable[0].freq);
    AD9910_Delay_ms(2);

    ugbw_setTimerPeriod(gFreqTable[0].load);
    AD9910_Delay_ms(1);

    ugbw_doAcquisition();  /* 丢弃 */

    float vpp_ref = 0.0f;
    {
        float sum = 0.0f;
        int   n   = 0;
        for (int a = 0; a < 3; a++) {
            ugbw_doAcquisition();
            VMeasResult_t r = VMeas_measure(gADC1Buf, ADC_BUF_SIZE,
                                            VREF, ADC_BITS);
            if (r.vpp > 0) { sum += (float)r.vpp; n++; }
        }
        if (n == 0) {
#if UGBW_DIAG_UART
            UART_puts("UGBW ERR: no Vpp at ref freq\r\n");
#endif
            return;
        }
        vpp_ref = sum / (float)n;
    }

    /* 记录参考点 */
    {
        float fs = (float)TIMER_CLK_HZ / (float)(gFreqTable[0].load + 1);
        gUGBW_Snap[0].freq     = gFreqTable[0].freq;
        gUGBW_Snap[0].load     = gFreqTable[0].load;
        gUGBW_Snap[0].fs_hz    = (uint32_t)(fs + 0.5f);
        gUGBW_Snap[0].alias_hz = (uint32_t)ugbw_computeAlias(
                                   (float)gFreqTable[0].freq, gFreqTable[0].load);
        gUGBW_Snap[0].vpp      = (uint32_t)(vpp_ref + 0.5f);
        gUGBW_Snap[0].gain_norm = 1.0f;
    }
    UART_snapshot(0, &gUGBW_Snap[0]);

    /* ---- 2. 扫频 ---- */
    float    prev_gain_norm = 1.0f;
    uint32_t prev_freq      = gFreqTable[0].freq;

    for (int i = 1; i < UGBW_N_POINTS; i++) {
        Freq_convert((float)gFreqTable[i].freq);
        AD9910_Delay_ms(1);

        ugbw_setTimerPeriod(gFreqTable[i].load);
        AD9910_Delay_ms(1);

        ugbw_doAcquisition();  /* 丢弃 */
        ugbw_doAcquisition();  /* 测量 */

        VMeasResult_t r = VMeas_measure(gADC1Buf, ADC_BUF_SIZE,
                                        VREF, ADC_BITS);

        float gain_norm;
        if (r.vpp > 0 && vpp_ref > 1.0f) {
            gain_norm = (float)r.vpp / vpp_ref;
        } else {
            gain_norm = prev_gain_norm;
        }

        /* 记录快照 */
        {
            float fs = (float)TIMER_CLK_HZ / (float)(gFreqTable[i].load + 1);
            gUGBW_Snap[i].freq     = gFreqTable[i].freq;
            gUGBW_Snap[i].load     = gFreqTable[i].load;
            gUGBW_Snap[i].fs_hz    = (uint32_t)(fs + 0.5f);
            gUGBW_Snap[i].alias_hz = (uint32_t)ugbw_computeAlias(
                                       (float)gFreqTable[i].freq, gFreqTable[i].load);
            gUGBW_Snap[i].vpp      = r.vpp;
            gUGBW_Snap[i].gain_norm = gain_norm;
        }
        UART_snapshot(i, &gUGBW_Snap[i]);
        gUGBW_SnapCount = (uint8_t)(i + 1);

        result->n_measured = (uint32_t)(i + 1);

        /* ---- -3dB 检测 ---- */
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
#if UGBW_DIAG_UART
            {
                char b[64];
                sprintf(b, "--> -3dB @ %.0f Hz\r\n", (double)result->f_ugbw);
                UART_puts(b);
            }
#endif
            return;
        }

        prev_gain_norm = gain_norm;
        prev_freq      = gFreqTable[i].freq;
    }

#if UGBW_DIAG_UART
    UART_puts("--> -3dB not reached (f_ugbw > 2MHz)\r\n");
#endif
}

/* ================================================================
 *  恢复默认采样率: LOAD=39 → fs=100kHz
 * ================================================================ */
void UGBW_RestoreSampleRate(void)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = 39U;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_START;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
}
