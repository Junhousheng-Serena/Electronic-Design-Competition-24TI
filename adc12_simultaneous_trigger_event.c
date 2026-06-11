/*
 * adc12_simultaneous_trigger_event.c — 三阶段级联测试
 *
 * 测试流程:
 *   PHASE_UGBW       → 单位增益带宽 (欠采样 fs=f*25/26)
 *   PHASE_SLEWRATE   → 压摆率        (过采样 fs=2MHz)
 *   PHASE_STATIC_PWR → 静态功耗      (DDS=0, 继电器切电流取样)
 *
 * 当前激活: PHASE_SLEWRATE (单独测试压摆率)
 * 级联自动切换: 尚未启用, 通过 gPhase 手动指定阶段
 *
 * 采样率:
 *   SR 扫频: 固定 fs=2MHz (LOAD=15), 过采样保证过零点精度
 *   ADC 时钟: ULPCLK/1=32MHz, sampleTime=4cycle (syscfg 配置)
 *   AD9910: CFR1[13]=1, 每次 IO_UPDATE 相位归零
 *
 * 继电器:
 *   PA15 (swtich0) + PB14 (switch1) 同步 toggle
 *   信号通路 (UGBW/SR): 一路状态
 *   电流通路 (STATIC_PWR): 另一路状态
 */

#include "ti_msp_dl_config.h"
#include <stdio.h>
#include "vmeas.h"
#include "slewrate.h"
#include "AD9910.h"
#include "static_pwr.h"
#include "ugbw.h"


#define ADC_BUF_SIZE 1024

/* ---- DMA 缓冲区 ---- */
uint16_t gADC0Buf[ADC_BUF_SIZE];
uint16_t gADC1Buf[ADC_BUF_SIZE];

/* 采集完成标志: bit0=ADC0 DMA完成, bit1=ADC1 DMA完成 */
volatile uint8_t gADCDone;

/* ---- 调试变量（CCS Debug 视图直接观察） ---- */
volatile uint32_t gFreq0_x100 = 0;
volatile uint32_t gFreq1_x100 = 0;
volatile uint32_t gVpp0      = 0;
volatile uint32_t gVpp1      = 0;
volatile uint32_t gSR0_x100  = 0;
volatile uint32_t gSR1_x100  = 0;
volatile uint32_t gIccP_uA   = 0;
volatile uint32_t gIccN_uA   = 0;
volatile uint32_t gPwr_uWp   = 0;
volatile uint32_t gPwr_uWn   = 0;
volatile uint32_t gPwr_uW    = 0;
volatile uint32_t gSampleRate = 0;
volatile uint8_t  gSampMode  = 0;
volatile uint32_t gTick      = 0;

uint32_t freq ;
uint32_t load ;
/* ---- vmeas 滑动平均器 ---- */
VMeasAvg_t gAvgCh0;
VMeasAvg_t gAvgCh1;

#define TIMER_CLK_HZ   32000000UL

/* ================================================================
 *  继电器控制
 *
 *  PA15 (swtich0) + PB14 (switch1) 同步 toggle 切换电路
 *  - 信号通路: UGBW / SR 扫频时使用
 *  - 电流通路: 静态功耗测量时使用, 切换电流取样电阻到 ADC
 * ================================================================ */
static void Relay_toggle(void)
{
    DL_GPIO_togglePins(swtich0_PORT, swtich0_PIN_15_PIN);
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_3_PIN);
}

/* ================================================================
 *  三阶段测试框架
 *
 *  级联自动切换尚未启用, 当前通过 gPhase 手动指定测试阶段。
 *  后续启用时只需在每阶段完成后修改 gPhase 并调用对应 init。
 * ================================================================ */
typedef enum {
    PHASE_UGBW,         /* 单位增益带宽 */
    PHASE_SLEWRATE,     /* 压摆率         */
    PHASE_STATIC_PWR    /* 静态功耗       */
} TestPhase_t;

volatile TestPhase_t gPhase = PHASE_SLEWRATE;   /* 当前固定测试 SR */

/* ================================================================
 *  SR 压摆率扫频频率表 (10kHz ~ 500kHz, 对数步进, 18点)
 *
 *  fs = 2MHz 固定过采样, 保证 500kHz 时仍有 ~4 点/周期
 *  过零点 4 点最小二乘拟合足够
 * ================================================================ */
#define SR_N_POINTS  18

const uint32_t gSR_FreqTable[SR_N_POINTS] = {
     10000,   /*  0 */
     12587,   /*  1 */
     15845,   /*  2 */
     19945,   /*  3 */
     25105,   /*  4 */
     31601,   /*  5 */
     39777,   /*  6 */
     50068,   /*  7 */
     63022,   /*  8 */
     79329,   /*  9 */
     99856,   /* 10 */
    125693,   /* 11 */
    158217,   /* 12 */
    199154,   /* 13 */
    250686,   /* 14 */
    315550,   /* 15 */
    397200,   /* 16 */
    499986,   /* 17 */
};

/* ---- SR 扫频状态 ---- */
typedef enum {
    SR_PHASE_REF,       /* 最低频点取基准斜率 */
    SR_PHASE_SWEEP      /* 逐点扫频, 检测斜率饱和 */
} SR_SweepPhase_t;

static SR_SweepPhase_t gSRPhase          = SR_PHASE_REF;
static int             gSRSweepIdx        = 0;
static float           gSRSlopeRef_x1000  = 0.0f;   /* 基准斜率 (ADC1)     */
static float           gSRPrevSlope_x1000 = 0.0f;
static uint32_t        gSRPrevFreq        = 0;

/* ---- UGBW 逐点扫频状态 (保留, UGBW 测试时解注释即可) ---- */
// typedef enum {
//     UGBW_PHASE_REF,
//     UGBW_PHASE_SWEEP
// } UGBW_SweepPhase_t;
//
// static UGBW_SweepPhase_t gSweepPhase = UGBW_PHASE_REF;
// static int    gSweepIdx    = 0;
// static float  gVppRef      = 0.0f;
// static float  gPrevGain    = 1.0f;
// static uint32_t gPrevFreq  = 0;

static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

/* ---- UGBW_prepDMA: 配 DMA 准备触发, 不启动定时器 (UGBW/SR 共用) ---- */
static void UGBW_prepDMA(void)
{
    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_disableChannel(DMA, DMA_CH1_CHAN_ID);

    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)gADC0Buf);
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)gADC1Buf);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_BUF_SIZE);
    DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, ADC_BUF_SIZE);

    gADCDone = 0;

    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);
}

/*
 * UGBW_prepNextPoint: 为下一个频点配 DDS 频率 + 定时器采样率 (欠采样)
 * LOAD = UGBW_ComputeLoad(freq), 即 fs = f × 25/26
 *
 * (UGBW 测试时解注释使用)
 */
// static void UGBW_prepNextPoint(int idx)
// {
//     uint32_t target_freq = gUGBW_FreqTable[idx];
//     load = UGBW_ComputeLoad(target_freq);
//     float actual_fs = (float)TIMER_CLK_HZ / (float)(load + 1);
//     float perfect_freq = actual_fs * 26.0f / 25.0f;
//     Freq_convert(perfect_freq);
//     AD9910_Delay_ms(1);
//     DL_TimerA_setLoadValue(TIMER_0_INST, load);
//     AD9910_Delay_ms(1);
//     freq = (uint32_t)perfect_freq;
// }

/*
 * SR_prepNextPoint: 为下一个 SR 扫频频点配 DDS + 定时器 (过采样)
 *
 * fs = 2MHz 固定 (LOAD=15)
 * DDS 频率直接写目标频率, 无需混叠修正 (fs >> f 过采样)
 */
static void SR_prepNextPoint(int idx)
{
    uint32_t target_freq = gSR_FreqTable[idx];

    /* 固定 LOAD=15 → fs = 32MHz/16 = 2MHz */
    load = 15UL;

    /* DDS 频率: 直接写目标频率, 过采样无需混叠修正 */
    Freq_convert((float)target_freq);
    AD9910_Delay_ms(1);

    /* 写定时器 LOAD */
    DL_TimerA_setLoadValue(TIMER_0_INST, load);
    AD9910_Delay_ms(1);

    freq = target_freq;
}

int main(void)
{
    char buf[160];

    SYSCFG_DL_init();

    /* ---- AD9910 初始化 (CFR1[13]=1, 相位累加器自动清零) ---- */
    Init_ad9910();
    Write_Amplitude(50);   /* DDS 输出幅度, 经外部放大后 >8V 进运放 */

    /* ---- DMA 源地址 (一次配置, 不变) ---- */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    /*
     * 首次采集: 根据当前阶段预配 DDS+Timer
     *
     * 当前: PHASE_SLEWRATE → SR_prepNextPoint(0) → fs=2MHz, f=10kHz
     * UGBW 时: UGBW_prepNextPoint(0)
     */
    SR_prepNextPoint(0);
    UGBW_prepDMA();
    DL_TimerA_startCounter(TIMER_0_INST);

    while (1) {
        /* =========================================================
         *  1. 等待 DMA 完成 → 立刻停定时器
         * ========================================================= */
        while (gADCDone != 0x03) {
            __WFE();
        }
        DL_TimerA_stopCounter(TIMER_0_INST);
        gTick++;

        /* =========================================================
         *  2. 打印 ADC1 原始波形 (测试时解注释)
         * ========================================================= */
        // for (int i = 0; i < ADC_BUF_SIZE; i++) {
        //     sprintf(buf, "%5u\r\n", (unsigned int)gADC1Buf[i]);
        //     UART_putString(buf);
        // }

        /* =========================================================
         *  3. 公共测量: 读频率/采样率, VMeas 双通道
         * ========================================================= */
        uint32_t freq_cur = gSR_FreqTable[gSRSweepIdx];
        uint32_t load_cur = TIMA0->COUNTERREGS.LOAD;
        float fs_cur = (float)TIMER_CLK_HZ / (float)(load_cur + 1);

        VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);
        gSampleRate = (uint32_t)(fs_cur + 0.5f);

        /* ---- 更新通用调试变量 ---- */
        gVpp0      = r0.vpp;
        gVpp1      = r1.vpp;
        gFreq0_x100 = 0;   /* 置零, 无混叠下 f_alias=f */
        gFreq1_x100 = (uint32_t)((float)freq_cur / 100.0f + 0.5f);

        /* =========================================================
         *  4a. UGBW 扫频状态机 (保留, UGBW 测试时解注释)
         * ========================================================= */
        // if (gPhase == PHASE_UGBW) {
        //     if (gSweepPhase == UGBW_PHASE_REF) {
        //         if (r1.vpp > 0) {
        //             gVppRef     = (float)r1.vpp;
        //             gPrevGain   = 1.0f;
        //             gPrevFreq   = freq_cur;
        //             gSweepPhase = UGBW_PHASE_SWEEP;
        //             gSweepIdx   = 1;
        //
        //             sprintf(buf,
        //                 "## REF: f=%luHz Vpp_ref=%.0fLSB fs=%.1fkHz\r\n",
        //                 (unsigned long)freq_cur, (double)gVppRef,
        //                 (double)fs_cur / 1000.0);
        //             UART_putString(buf);
        //         } else {
        //             UART_putString("## ERR: no signal at ref freq!\r\n");
        //         }
        //     } else {  /* UGBW_PHASE_SWEEP */
        //         float gain_norm;
        //         if (r1.vpp > 0 && gVppRef > 1.0f) {
        //             gain_norm = (float)r1.vpp / gVppRef;
        //         } else {
        //             gain_norm = gPrevGain;
        //         }
        //
        //         float fa_cur = UGBW_ComputeAlias((float)freq_cur, load_cur);
        //
        //         sprintf(buf,
        //             "#%2d f=%6luHz Vpp=%4uLSB g=%.4f fs=%.1fkHz a=%.1fkHz L=%lu\r\n",
        //             gSweepIdx, (unsigned long)freq_cur,
        //             (unsigned int)r1.vpp, (double)gain_norm,
        //             (double)fs_cur / 1000.0, (double)fa_cur / 1000.0,
        //             (unsigned long)load_cur);
        //         UART_putString(buf);
        //
        //         /* 检测 -3dB 穿越 */
        //         if (gain_norm < 0.707f && gPrevGain >= 0.707f && gSweepIdx > 0) {
        //             float f_ugbw;
        //             if (gain_norm < gPrevGain) {
        //                 float t = (0.707f - gPrevGain) / (gain_norm - gPrevGain);
        //                 f_ugbw = (float)gPrevFreq
        //                        + t * (float)(freq_cur - gPrevFreq);
        //             } else {
        //                 f_ugbw = (float)gPrevFreq;
        //             }
        //             sprintf(buf,
        //                 ">>> -3dB @ %.0f Hz | lo=%luHz(g=%.3f) hi=%luHz(g=%.3f) <<<\r\n",
        //                 (double)f_ugbw,
        //                 (unsigned long)gPrevFreq, (double)gPrevGain,
        //                 (unsigned long)freq_cur, (double)gain_norm);
        //             UART_putString(buf);
        //
        //             /* 重新开始扫频 */
        //             gSweepPhase = UGBW_PHASE_REF;
        //             gSweepIdx   = 0;
        //         } else {
        //             gPrevGain = gain_norm;
        //             gPrevFreq = freq_cur;
        //             gSweepIdx++;
        //
        //             if (gSweepIdx >= UGBW_N_POINTS) {
        //                 UART_putString(
        //                     ">>> -3dB NOT REACHED (>2MHz), restart <<<\r\n");
        //                 gSweepPhase = UGBW_PHASE_REF;
        //                 gSweepIdx   = 0;
        //             }
        //         }
        //     }
        // }

        /* =========================================================
         *  4b. SR 压摆率扫频状态机 (当前激活)
         *
         *  判据: 过零点斜率不再随频率线性增长 → SR 已饱和
         *  基准: 第0点 10kHz (正弦区, 斜率 = πf·Vpp)
         *  检测: 实测斜率 / 预期斜率 < 0.5 → SR 饱和
         * ========================================================= */
        if (gPhase == PHASE_SLEWRATE) {
            /* 双通道过零点斜率 */
            uint32_t slope0 = SlewRate_zeroCrossSlope(gADC0Buf,
                                    ADC_BUF_SIZE, r0.vdc);
            uint32_t slope1 = SlewRate_zeroCrossSlope(gADC1Buf,
                                    ADC_BUF_SIZE, r1.vdc);

            /* 换算为 SR (V/μs × 100) */
            gSR0_x100 = SlewRate_slopeToSR(slope0, gSampleRate, 3.3f, 12);
            gSR1_x100 = SlewRate_slopeToSR(slope1, gSampleRate, 3.3f, 12);

            if (gSRPhase == SR_PHASE_REF) {
                /* ---- 第0点: 记录基准斜率 ---- */
                if (slope1 > 0) {
                    gSRSlopeRef_x1000  = (float)slope1;
                    gSRPrevSlope_x1000 = (float)slope1;
                    gSRPrevFreq        = freq_cur;
                    gSRPhase           = SR_PHASE_SWEEP;
                    gSRSweepIdx        = 1;

                    sprintf(buf,
                        "## SR_REF: f=%luHz slp0=%lu slp1=%lu_x1000 "
                        "SR0=%lu SR1=%lu fs=%.0fkHz\r\n",
                        (unsigned long)freq_cur,
                        (unsigned long)slope0, (unsigned long)slope1,
                        (unsigned long)gSR0_x100, (unsigned long)gSR1_x100,
                        (double)fs_cur / 1000.0);
                    UART_putString(buf);
                } else {
                    UART_putString("## SR_ERR: no zero-crossing at ref freq!\r\n");
                }
            } else {  /* SR_PHASE_SWEEP */
                /*
                 * 预期斜率 = 基准斜率 × (f_cur / f_ref)
                 * 因为正弦区过零点斜率 = π·Vpp·f, 与 f 成正比
                 */
                float expected = gSRSlopeRef_x1000
                               * (float)freq_cur / (float)gSR_FreqTable[0];
                float ratio = (expected > 0.1f)
                            ? (float)slope1 / expected
                            : 1.0f;

                sprintf(buf,
                    "SR#%2d f=%6luHz slp=%5lu_x1000 exp=%.0f ratio=%.3f "
                    "SR0=%lu SR1=%lu\r\n",
                    gSRSweepIdx, (unsigned long)freq_cur,
                    (unsigned long)slope1, (double)expected, (double)ratio,
                    (unsigned long)gSR0_x100, (unsigned long)gSR1_x100);
                UART_putString(buf);

                /*
                 * SR 饱和判据:
                 *   实测/预期 < 0.5 且已经跑了 2 点以上
                 *   说明频率涨了但斜率没跟上 → SR 已经限制输出
                 */
                if (ratio < 0.5f && gSRSweepIdx > 1) {
                    /* 报告当前 SR 值 (ADC1 通道) */
                    uint32_t sr_final = (uint32_t)(
                        (float)gSR1_x100
                        + (float)gSRPrevSlope_x1000
                            / gSRSlopeRef_x1000 * (float)gSR1_x100
                        ) / 2UL;  /* 取当前与上一点的中间值 */

                    sprintf(buf,
                        ">>> SR=%.2fV/us @ f=%luHz "
                        "(slp=%lu_x1000 ratio=%.3f) <<<\r\n",
                        (double)sr_final / 100.0,
                        (unsigned long)freq_cur,
                        (unsigned long)slope1, (double)ratio);
                    UART_putString(buf);

                    /* 重新开始 SR 扫频 */
                    gSRPhase    = SR_PHASE_REF;
                    gSRSweepIdx = 0;
                } else {
                    gSRPrevSlope_x1000 = (float)slope1;
                    gSRPrevFreq        = freq_cur;
                    gSRSweepIdx++;

                    if (gSRSweepIdx >= SR_N_POINTS) {
                        UART_putString(
                            ">>> SR NOT REACHED (>500kHz), restart <<<\r\n");
                        gSRPhase    = SR_PHASE_REF;
                        gSRSweepIdx = 0;
                    }
                }
            }
        }

        /* ---- 静态功耗 (保留, 测试时解注释) ---- */
        // if (gPhase == PHASE_STATIC_PWR) {
        //     float rShunt = 30.0f;
        //     float gain   = 600.0f;
        //     float vccP   = 12.0f;
        //     float vccN   = 12.0f;
        //
        //     gIccP_uA = StaticPwr_LSBtoIcc(r0.vdc, rShunt, gain, 3.3f, 12);
        //     gIccN_uA = StaticPwr_LSBtoIcc(r1.vdc, rShunt, gain, 3.3f, 12);
        //     gPwr_uWp  = StaticPwr_computePower(gIccP_uA, vccP);
        //     gPwr_uWn  = StaticPwr_computePower(gIccN_uA, vccN);
        //     gPwr_uW   = gPwr_uWp + gPwr_uWn;
        //
        //     sprintf(buf,
        //         "## PWR: Icc+=%luuA Icc-=%luuA P+=%luuW P-=%luuW Ptot=%luuW\r\n",
        //         (unsigned long)gIccP_uA, (unsigned long)gIccN_uA,
        //         (unsigned long)gPwr_uWp, (unsigned long)gPwr_uWn,
        //         (unsigned long)gPwr_uW);
        //     UART_putString(buf);
        // }

        /* =========================================================
         *  5. 准备下一次采集
         *
         *  当前: PHASE_SLEWRATE → SR_prepNextPoint()
         *  UGBW 时解注释: UGBW_prepNextPoint(gSweepIdx)
         *  STATIC_PWR 时: 无需扫频, 可固定间隔重测
         * ========================================================= */
        SR_prepNextPoint(gSRSweepIdx);
        // UGBW_prepNextPoint(gSweepIdx);   /* UGBW 测试时解注释, 同时注释上行 */
        UGBW_prepDMA();
        DL_TimerA_startCounter(TIMER_0_INST);
    }
}

void ADC12_0_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
        case DL_ADC12_IIDX_DMA_DONE:
            gADCDone |= 0x01;
            break;
        default:
            break;
    }
}

void ADC12_1_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_1_INST)) {
        case DL_ADC12_IIDX_DMA_DONE:
            gADCDone |= 0x02;
            break;
        default:
            break;
    }
}
