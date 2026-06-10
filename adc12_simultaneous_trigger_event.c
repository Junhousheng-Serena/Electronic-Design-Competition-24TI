/*
 * adc12_simultaneous_trigger_event.c — UGBW 逐点扫频测试
 *
 * 流程:
 *   上电 → 配 DDS+Timer(第0点) → while 循环:
 *     prepDMA → startCounter → 等 DMA 完成 → stopCounter
 *     → 打印波形 + VMeas + 状态机
 *     → 配 DDS+Timer(下一点)  ← 关键: 在计算结束后为下轮做准备
 *
 * 采样率:
 *   UGBW 扫频: 欠采样 fs=f*25/26, 由 UGBW_ComputeLoad() 动态计算
 *   ADC 时钟: ULPCLK/1=32MHz, sampleTime=4cycle (syscfg 配置)
 *   AD9910: CFR1[13]=1, 每次 IO_UPDATE 相位归零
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

static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

/* ---- UGBW 逐点扫频状态 ---- */
typedef enum {
    UGBW_PHASE_REF,
    UGBW_PHASE_SWEEP
} UGBW_SweepPhase_t;

static UGBW_SweepPhase_t gSweepPhase = UGBW_PHASE_REF;
static int    gSweepIdx    = 0;
static float  gVppRef      = 0.0f;
static float  gPrevGain    = 1.0f;
static uint32_t gPrevFreq  = 0;

/*
 * UGBW_prepDMA: 配 DMA 准备触发, 不启动定时器
 */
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
 * 为下一个频点配 DDS 频率
 * 定时器周期已由 syscfg 固化 (不再运行时修改 LOAD)
 * 此处只配 AD9910, 保证 fs = f * 25/26 严格欠采样
 */
static void UGBW_prepNextPoint(int idx)
{
    // 1. 读取硬件 LOAD 寄存器, 反推真实 fs
    load = TIMA0->COUNTERREGS.LOAD;
    float actual_fs = (float)TIMER_CLK_HZ / (float)(load + 1);

    // 2. 反推完美信号频率 = fs * 26/25
    float perfect_freq = actual_fs * 26.0f / 25.0f;

    // 3. 只配 AD9910 频率
    Freq_convert(perfect_freq);
    AD9910_Delay_ms(1);

    freq = (uint32_t)perfect_freq;
}

int main(void)
{
    char buf[160];

    SYSCFG_DL_init();

    /* ---- 诊断: 读 TIMA0 硬件寄存器 (syscfg 初始化后) ---- */
    uint32_t diag_load   = TIMA0->COUNTERREGS.LOAD;
    uint32_t diag_ctrctl = TIMA0->COUNTERREGS.CTRCTL;
    uint32_t diag_cclkctl= TIMA0->COMMONREGS.CCLKCTL;
    uint32_t diag_cps    = TIMA0->COUNTERREGS.CPS;

    /* ---- AD9910 初始化 (CFR1[13]=1, 相位累加器自动清零) ---- */
    Init_ad9910();
    Write_Amplitude(200);

    /* ---- DMA 源地址 (一次配置, 不变) ---- */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    /* ---- UGBW 频率表已预定义 (gUGBW_FreqTable[]) ---- */

    /* ---- 首次采集: 预配 DDS+Timer → DMA → 启动定时器 ---- */
    UGBW_prepNextPoint(0);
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
         *  2. 打印 ADC1 原始波形
         * ========================================================= */
        for (int i = 0; i < ADC_BUF_SIZE; i++) {
            sprintf(buf, "%5u\r\n", (unsigned int)gADC1Buf[i]);
            UART_putString(buf);
        }

        /* =========================================================
         *  3. 诊断: dump TIMA0 硬件寄存器
         * ========================================================= */
        sprintf(buf, "# LOAD=%lu CTRCTL=0x%08lX CCLKCTL=0x%08lX CPS=%lu fs=%.1fkHz\r\n",
            (unsigned long)TIMA0->COUNTERREGS.LOAD,
            (unsigned long)TIMA0->COUNTERREGS.CTRCTL,
            (unsigned long)TIMA0->COMMONREGS.CCLKCTL,
            (unsigned long)TIMA0->COUNTERREGS.CPS,
            (double)((float)TIMER_CLK_HZ / (float)(TIMA0->COUNTERREGS.LOAD + 1)) / 1000.0);
        UART_putString(buf);

        /* =========================================================
         *  4. 推进扫频 — 注释掉, 仅测 300kHz
         * ========================================================= */
//        gSweepIdx++;
//        if (gSweepIdx >= UGBW_N_POINTS) {
//            gSweepIdx = 0;
//        }

        /* =========================================================
         *  5. 准备下一次采集 (固定 300kHz)
         * ========================================================= */
        UGBW_prepNextPoint(0);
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
