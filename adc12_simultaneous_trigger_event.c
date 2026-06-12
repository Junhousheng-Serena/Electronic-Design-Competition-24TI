/*
 * adc12_simultaneous_trigger_event.c — 级联测试
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │  上电  继电器默认: SR 电路 (ADC1)                            │
 * │   │                                                         │
 * │   ▼                                                         │
 * │  ┌──────────┐    继电器切换    ┌──────────┐                 │
 * │  │ 压摆率   │ ──────────────→ │ UGBW     │                 │
 * │  │ ADC1     │ ←────────────── │ ADC1     │                 │
 * │  └──────────┘   继电器切回     └──────────┘                 │
 * │       │                             │                       │
 * │       └──────── 循环 ──────────────┘                       │
 * │                                                             │
 * │  ADC0 ──── 静态功耗 ──── (全程并行, 独立通道)               │
 * └─────────────────────────────────────────────────────────────┘
 *
 * 硬件拓扑:
 *   AD9910 DDS → 外部放大 → [继电器: PA15+PB14+PB2]
 *       ├─ SR 电路  → 待测运放 → ADC1 (过零点斜率, DDS=450mV)
 *       └─ UGBW 电路 → 待测运放 → ADC1 (测幅 -3dB,   DDS=50mV)
 *
 *   ADC0 → 电流取样运放 → 静态功耗 (独立, 全程并行)
 *
 * 继电器: PA15 + PB3 + PB2 同步 toggle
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

uint32_t freq;
uint32_t load;

/* ---- vmeas 滑动平均器 ---- */
VMeasAvg_t gAvgCh0;
VMeasAvg_t gAvgCh1;

#define TIMER_CLK_HZ   32000000UL

/* ================================================================
 *  继电器控制 — PA15 + PB3 + PB2 同步 toggle
 * ================================================================ */
static void Relay_toggle(void)
{
    DL_GPIO_togglePins(swtich0_PORT, swtich0_PIN_15_PIN);    /* PA15 */
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_3_PIN);     /* PB3  */
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_2_PIN);     /* PB2  */
}

/* ================================================================
 *  测试阶段 (仅控 ADC1)
 * ================================================================ */
typedef enum {
    PHASE_SLEWRATE,     /* 压摆率 (上电默认) */
    PHASE_UGBW          /* 单位增益带宽    */
} TestPhase_t;

volatile TestPhase_t gPhase = PHASE_SLEWRATE;

/* ---- 静态功耗参数 ---- */
#define PWR_RSHUNT  30.0f
#define PWR_GAIN    600.0f
#define PWR_VCCP    12.0f
#define PWR_VCCN    12.0f

/* ================================================================
 *  UART 输出
 * ================================================================ */
static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

/* ================================================================
 *  prepDMA (两路共用)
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

    /* ---- AD9910 初始化 ---- */
    Init_ad9910();

    /* ---- DMA 源地址 ---- */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    /* 上电: SR 扫频 (ADC1), DDS=450mV */
    gPhase = PHASE_SLEWRATE;
    Write_Amplitude(450);
    SlewRate_Init();
    SlewRate_prepNextPoint(0);
    prepDMA();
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
         *  2. 读取当前阶段参数
         * ========================================================= */
        uint32_t freq_cur;
        uint32_t load_cur;

        if (gPhase == PHASE_SLEWRATE) {
            freq_cur = SlewRate_getCurrFreq();
            load_cur = SlewRate_getLoad();
        } else {
            freq_cur = UGBW_getCurrFreq();
            load_cur = UGBW_getLoad();
        }

        float fs_cur = (float)TIMER_CLK_HZ / (float)(load_cur + 1);
        gSampleRate  = (uint32_t)(fs_cur + 0.5f);
        freq = freq_cur;
        load = load_cur;

        /* =========================================================
         *  3. VMeas 双通道
         *     ADC0 → 静态功耗  (全程并行)
         *     ADC1 → SR / UGBW
         * ========================================================= */
        VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);

        /* ---- 静态功耗 (ADC0, 全程计算) ---- */
        gIccP_uA = StaticPwr_LSBtoIcc(r0.vdc, PWR_RSHUNT, PWR_GAIN, 3.3f, 12);
        gPwr_uWp = StaticPwr_computePower(gIccP_uA, PWR_VCCP);
        gPwr_uWn = StaticPwr_computePower(gIccN_uA, PWR_VCCN);
        gPwr_uW  = gPwr_uWp + gPwr_uWn;

        /* ---- 通用调试变量 ---- */
        gVpp0       = r0.vpp;
        gVpp1       = r1.vpp;
        gFreq0_x100 = (uint32_t)((float)freq_cur / 100.0f + 0.5f);
        gFreq1_x100 = (uint32_t)((float)freq_cur / 100.0f + 0.5f);

        /* =========================================================
         *  4. 当前阶段处理 (ADC1)
         * ========================================================= */
        bool phase_done = false;

        if (gPhase == PHASE_SLEWRATE) {
            char msg[160];
            phase_done = SlewRate_Process(gADC1Buf, ADC_BUF_SIZE,
                                          &r1, gSampleRate,
                                          &gSR1_x100,
                                          msg, sizeof(msg));
            if (msg[0] != '\0') UART_putString(msg);
        }
        else {  /* PHASE_UGBW */
            char msg[160];
            phase_done = UGBW_Process(&r1, msg, sizeof(msg));
            if (msg[0] != '\0') UART_putString(msg);
        }

        /* ---- 每轮结束时打印一次静态功耗 ---- */
        if (phase_done) {
            char pwrMsg[80];
            sprintf(pwrMsg,
                "## PWR: Icc=%luuA Ptot=%luuW\r\n",
                (unsigned long)gIccP_uA, (unsigned long)gPwr_uW);
            UART_putString(pwrMsg);
        }

        /* =========================================================
         *  5. 阶段切换
         * ========================================================= */
        if (phase_done) {
            if (gPhase == PHASE_SLEWRATE) {
                Relay_toggle();
                gPhase = PHASE_UGBW;
                Write_Amplitude(50);
                UGBW_ScanInit();
                UART_putString(">>> SWITCH: SR → UGBW\r\n");
            } else {
                Relay_toggle();
                gPhase = PHASE_SLEWRATE;
                Write_Amplitude(450);
                SlewRate_Init();
                UART_putString(">>> SWITCH: UGBW → SR\r\n");
            }
        }

        /* =========================================================
         *  6. 准备下一次采集 (ADC1 侧)
         * ========================================================= */
        if (gPhase == PHASE_SLEWRATE) {
            SlewRate_prepNextPoint(SlewRate_getCurrIdx());
        } else {
            UGBW_prepNextPoint(UGBW_getCurrIdx());
        }

        prepDMA();
        DL_TimerA_startCounter(TIMER_0_INST);
    }
}

/* ================================================================
 *  ADC DMA 完成中断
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
