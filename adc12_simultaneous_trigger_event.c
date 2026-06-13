/*
 * adc12_simultaneous_trigger_event.c — 三阶段串行测试
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │  上电 → PHASE_1 SR (450mV) → PHASE_2 功耗 (0mV) → PHASE_3 UGBW (50mV)
 * │    ↑                                                      │
 * │    └──────────────── 循环 ────────────────────────────────┘
 * │
 * │  ADC0: 静态功耗取样  (PHASE_2 采集)
 * │  ADC1: SR / UGBW     (PHASE_1/3 采集)
 * │
 * │  继电器 PA15+PB3+PB2: 同时 toggle, 切换 SR电路 ↔ UGBW电路
 * │  (静态功耗阶段的继电器状态 TBD)
 * │
 * │  DDS:  SR=450mV  |  功耗=0mV  |  UGBW=50mV
 * └─────────────────────────────────────────────────────────────┘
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
uint16_t gADC0Buf[ADC_BUF_SIZE];   /* ADC0: 静态功耗 */
uint16_t gADC1Buf[ADC_BUF_SIZE];   /* ADC1: SR / UGBW */

/* 采集完成标志: bit0=ADC0 DMA完成, bit1=ADC1 DMA完成 */
volatile uint8_t gADCDone;

/* ---- 调试变量 ---- */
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

uint32_t freq;
uint32_t load;

VMeasAvg_t gAvgCh0;
VMeasAvg_t gAvgCh1;

#define TIMER_CLK_HZ   32000000UL

/* ================================================================
 *  继电器 — PA15 + PB3 + PB2 同步 toggle
 * ================================================================ */
static void Relay_toggle(void)
{
    DL_GPIO_togglePins(swtich0_PORT, swtich0_PIN_15_PIN);    /* PA15 */
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_3_PIN);     /* PB3  */
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_2_PIN);     /* PB2  */
}

/* ================================================================
 *  三阶段枚举
 * ================================================================ */
typedef enum {
    PHASE_SLEWRATE,     /* 压摆率   DDS=450mV, ADC1, 扫频 */
    PHASE_STATIC_PWR,   /* 静态功耗 DDS=0mV,   ADC0+ADC1, 单次 */
    PHASE_UGBW          /* 增益带宽 DDS=50mV,  ADC1, 扫频 */
} TestPhase_t;

volatile TestPhase_t gPhase = PHASE_SLEWRATE;

/* 静态功耗参数 */
#define PWR_RSHUNT  30.0f
#define PWR_GAIN    25.0f
#define PWR_VCCP    12.0f
#define PWR_VCCN    12.0f

/* 三项滑动平均 */
SlidingAvg_t gSRAvg, gPwrAvg, gBWAvg;
uint32_t gSR_smoothed = 0;   /* 平滑后 SR ×100     */
uint32_t gPwrSmoothed = 0;   /* 平滑后总功耗 uW     */
uint32_t gBW_smoothed = 0;   /* 平滑后带宽 Hz       */

/* UGBW / SR 默认采样率 — 在各自 prepNextPoint 中覆写 */
#define PWR_SAMPLE_LOAD  15UL    /* 静态功耗阶段用固定 2MHz */

/* ================================================================
 *  UART
 * ================================================================ */
static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

/* ================================================================
 *  prepDMA
 * ================================================================ */
static void prepDMA(void)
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

int main(void)
{
    SYSCFG_DL_init();
    Init_ad9910();

    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);
    SlidingAvg_Init(&gSRAvg);
    SlidingAvg_Init(&gPwrAvg);
    SlidingAvg_Init(&gBWAvg);

    /* 上电: SR, DDS=450mV */
    gPhase = PHASE_SLEWRATE;
    Write_Amplitude(450);
    SlewRate_Init();
    SlewRate_prepNextPoint(0);
    prepDMA();
    DL_TimerA_startCounter(TIMER_0_INST);

    while (1) {
        /* =========================================================
         *  1. 等待 DMA 完成
         * ========================================================= */
        while (gADCDone != 0x03) {
            __WFE();
        }
        DL_TimerA_stopCounter(TIMER_0_INST);
        gTick++;

        /* =========================================================
         *  2. 读取频率/采样率
         * ========================================================= */
        uint32_t freq_cur;
        uint32_t load_cur;

        if (gPhase == PHASE_SLEWRATE) {
            freq_cur = SlewRate_getCurrFreq();
            load_cur = SlewRate_getLoad();
        } else if (gPhase == PHASE_UGBW) {
            freq_cur = UGBW_getCurrFreq();
            load_cur = UGBW_getLoad();
        } else {
            /* STATIC_PWR: DDS=0, 固定采样率 */
            freq_cur = 0;
            load_cur = PWR_SAMPLE_LOAD;
        }

        float fs_cur    = (float)TIMER_CLK_HZ / (float)(load_cur + 1);
        gSampleRate     = (uint32_t)(fs_cur + 0.5f);
        freq = freq_cur;
        load = load_cur;

        /* =========================================================
         *  3. VMeas 双通道
         * ========================================================= */
        VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);

        gVpp0 = r0.vpp;
        gVpp1 = r1.vpp;
        gFreq0_x100 = (uint32_t)((float)freq_cur / 100.0f + 0.5f);
        gFreq1_x100 = gFreq0_x100;

        /* =========================================================
         *  4. 当前阶段处理
         * ========================================================= */
        bool phase_done = false;

        if (gPhase == PHASE_SLEWRATE) {
            /* ---- SR: ADC1, 过零点斜率, 扫全表取 max ---- */
            SlewRateResult_t sr_res;
            phase_done = SlewRate_Process(gADC1Buf, ADC_BUF_SIZE,
                                          &r1, gSampleRate,
                                          &gSR1_x100,
                                          &sr_res);

            /* 格式化调试输出 */
            char msg[160];
            if (sr_res.is_final) {
                sprintf(msg,
                    ">>> SR=%.2fV/us @ f=%luHz (max over %d points) <<<\r\n",
                    (double)sr_res.sr_final_x100 / 100.0,
                    (unsigned long)sr_res.sr_max_freq,
                    sr_res.total_points);
            } else {
                sprintf(msg,
                    "SR#%2d f=%6luHz slp=%5lu_x1000 SR0=%lu_x100 "
                    "max=%lu_x100 @%luHz\r\n",
                    sr_res.sweep_idx, (unsigned long)sr_res.freq_hz,
                    (unsigned long)sr_res.slope_x1000,
                    (unsigned long)sr_res.sr_x100,
                    (unsigned long)sr_res.sr_max_x100,
                    (unsigned long)sr_res.sr_max_freq);
            }
            UART_putString(msg);
        }
        else if (gPhase == PHASE_STATIC_PWR) {
            /* ---- 静态功耗: ADC0 单端测一路 ICC, 总功耗 ×2 ---- */
            gIccP_uA = StaticPwr_LSBtoIcc(r0.vdc, PWR_RSHUNT, PWR_GAIN, 3.3f, 12);
            gPwr_uWp = StaticPwr_computePower(gIccP_uA, PWR_VCCP);
            gPwr_uW  = gPwr_uWp * 2UL;

            /* 8 次滑动平均平滑 */
            gPwrSmoothed = SlidingAvg_Update(&gPwrAvg, gPwr_uW);

            char msg[96];
            sprintf(msg,
                "## PWR: Icc=%luuA P=%luuW (x2=%luuW) avg=%luuW\r\n",
                (unsigned long)gIccP_uA,
                (unsigned long)gPwr_uWp, (unsigned long)gPwr_uW,
                (unsigned long)gPwrSmoothed);
            UART_putString(msg);

            phase_done = true;
        }
        else {  /* PHASE_UGBW */
            /* ---- UGBW: ADC1, Vpp 衰减 → -3dB ---- */
            UGBWResult_t ugbw_res;
            phase_done = UGBW_Process(&r1, &ugbw_res);

            /* 格式化调试输出 */
            char msg[160];
            if (ugbw_res.error) {
                sprintf(msg, "## UGBW_ERR: no signal at ref freq!\r\n");
            } else if (ugbw_res.is_ref) {
                sprintf(msg,
                    "## UGBW_REF: f=%luHz Vpp_ref=%.0fLSB fs=%.1fkHz alias=%.1fkHz\r\n",
                    (unsigned long)ugbw_res.freq_hz, (double)ugbw_res.vpp_ref,
                    (double)ugbw_res.fs_khz, (double)ugbw_res.fa_khz);
            } else if (ugbw_res.found) {
                /* 当前点 + -3dB 汇总 */
                sprintf(msg,
                    "UGBW#%2d f=%6luHz Vpp=%4uLSB g=%.4f fs=%.1fkHz a=%.1fkHz L=%lu\r\n"
                    ">>> -3dB @ %.0f Hz | lo=%luHz(g=%.3f) hi=%luHz(g=%.3f) <<<\r\n",
                    ugbw_res.sweep_idx, (unsigned long)ugbw_res.freq_hz,
                    (unsigned int)ugbw_res.vpp_lsb, (double)ugbw_res.gain_norm,
                    (double)ugbw_res.fs_khz, (double)ugbw_res.fa_khz,
                    (unsigned long)ugbw_res.load,
                    (double)ugbw_res.f_3db,
                    (unsigned long)ugbw_res.freq_lo, (double)ugbw_res.gain_lo,
                    (unsigned long)ugbw_res.freq_hi, (double)ugbw_res.gain_hi);
            } else if (ugbw_res.not_reached) {
                sprintf(msg,
                    "UGBW#%2d f=%6luHz Vpp=%4uLSB g=%.4f fs=%.1fkHz a=%.1fkHz L=%lu\r\n"
                    ">>> -3dB NOT REACHED (>2MHz), restart <<<\r\n",
                    ugbw_res.sweep_idx, (unsigned long)ugbw_res.freq_hz,
                    (unsigned int)ugbw_res.vpp_lsb, (double)ugbw_res.gain_norm,
                    (double)ugbw_res.fs_khz, (double)ugbw_res.fa_khz,
                    (unsigned long)ugbw_res.load);
            } else {
                sprintf(msg,
                    "UGBW#%2d f=%6luHz Vpp=%4uLSB g=%.4f fs=%.1fkHz a=%.1fkHz L=%lu\r\n",
                    ugbw_res.sweep_idx, (unsigned long)ugbw_res.freq_hz,
                    (unsigned int)ugbw_res.vpp_lsb, (double)ugbw_res.gain_norm,
                    (double)ugbw_res.fs_khz, (double)ugbw_res.fa_khz,
                    (unsigned long)ugbw_res.load);
            }
            UART_putString(msg);
        }

        /* =========================================================
         *  5. 阶段切换
         * ========================================================= */
        if (phase_done) {
            if (gPhase == PHASE_SLEWRATE) {
                /* SR → 静态功耗: 继电器不动, DDS=0 */
                gPhase = PHASE_STATIC_PWR;
                Write_Amplitude(0);
                DL_TimerA_setLoadValue(TIMER_0_INST, PWR_SAMPLE_LOAD);
                UART_putString(">>> SWITCH: SR → PWR\r\n");
            }
            else if (gPhase == PHASE_STATIC_PWR) {
                /* 静态功耗 → UGBW: 切继电器, DDS=50mV */
                Relay_toggle();
                gPhase = PHASE_UGBW;
                Write_Amplitude(50);
                UGBW_ScanInit();
                UART_putString(">>> SWITCH: PWR → UGBW\r\n");
            }
            else {  /* PHASE_UGBW */
                /* UGBW → SR: 切继电器, DDS=450mV */
                Relay_toggle();
                gPhase = PHASE_SLEWRATE;
                Write_Amplitude(450);
                SlewRate_Init();
                UART_putString(">>> SWITCH: UGBW → SR\r\n");
            }

            /* ---- 三项滑动平均：新阶段=刚完成旧阶段 ---- */
            /* 注: 静态功耗已在前面 avg= 处更新, 此处不重复 */
            if (gPhase == PHASE_STATIC_PWR) {
                /* 刚完成 SR */
                uint32_t sr = SlewRate_getLastMaxSR();
                if (sr > 0) gSR_smoothed = SlidingAvg_Update(&gSRAvg, sr);
            }
            else if (gPhase == PHASE_SLEWRATE) {
                /* 刚完成 UGBW */
                uint32_t bw = UGBW_getLastFreq();
                if (bw > 0) gBW_smoothed = SlidingAvg_Update(&gBWAvg, bw);
            }

            char line[96];
            uint32_t sr_comp = gSR_smoothed * 27UL / 10UL;  /* ×2.7 补偿 */
            uint32_t srv = sr_comp / 100UL;
            uint32_t src = sr_comp % 100UL;
            uint32_t pwm = gPwrSmoothed / 1000UL;
            sprintf(line,
                "SR=%lu.%02luV/us P=%lumW BW=%luHz\r\n",
                (unsigned long)srv, (unsigned long)src,
                (unsigned long)pwm, (unsigned long)gBW_smoothed);
            UART_putString(line);
        }

        /* =========================================================
         *  6. 准备下一次采集
         * ========================================================= */
        if (gPhase == PHASE_SLEWRATE) {
            SlewRate_prepNextPoint(SlewRate_getCurrIdx());
        } else if (gPhase == PHASE_UGBW) {
            UGBW_prepNextPoint(UGBW_getCurrIdx());
        }
        /* STATIC_PWR: LOAD 已在切换时配置, 无需 prepNextPoint */

        prepDMA();
        DL_TimerA_startCounter(TIMER_0_INST);
    }
}

/* ================================================================
 *  ADC DMA 中断
 * ================================================================ */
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
