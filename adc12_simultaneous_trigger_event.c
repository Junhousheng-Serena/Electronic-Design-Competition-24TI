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
 * 为下一个频点配 DDS 频率 + 定时器采样率
 * LOAD = UGBW_ComputeLoad(freq), 即 fs = f × 25/26
 * 用 DL_TimerA_initTimerMode 完整重配定时器 (setLoadValue 实测不生效!)
 */
static void UGBW_prepNextPoint(int idx)
{
    // 1. 查表获取目标频率
    uint32_t target_freq = gUGBW_FreqTable[idx];

    // 2. 算出一个整数的 Timer Load (此时会产生截断)
    load = UGBW_ComputeLoad(target_freq);

    // 3. 计算截断后【真实的采样率 fs】
    float actual_fs = (float)TIMER_CLK_HZ / (float)(load + 1);

    // 4. 高级技巧：反推完美的信号频率 (保证严格的 25/26 比例)
    float perfect_freq = actual_fs * 26.0f / 25.0f;

    // 5. 把这个带有小数的完美频率发给 AD9910 (而不是 target_freq)
    Freq_convert(perfect_freq);
    AD9910_Delay_ms(1);

    // 6. 重配定时器周期 (必须 disableClock→initTimerMode→enableClock)
    DL_TimerA_disableClock(TIMER_0_INST);
    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = load;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_STOP;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);
    DL_TimerA_enableClock(TIMER_0_INST);

    // 7. initTimerMode 后必须重配 event/publisher, 否则 ADC 丢失触发
    DL_TimerA_enableEvent(TIMER_0_INST,
        DL_TIMERA_EVENT_ROUTE_1, DL_TIMERA_EVENT_ZERO_EVENT);
    DL_TimerA_setPublisherChanID(TIMER_0_INST,
        DL_TIMERA_PUBLISHER_INDEX_0, TIMER_0_INST_PUB_0_CH);
    DL_TimerA_enableEvent(TIMER_0_INST,
        DL_TIMERA_EVENT_ROUTE_2, DL_TIMERA_EVENT_ZERO_EVENT);
    DL_TimerA_setPublisherChanID(TIMER_0_INST,
        DL_TIMERA_PUBLISHER_INDEX_1, TIMER_0_INST_PUB_1_CH);

    AD9910_Delay_ms(1);

    // 更新显示用的变量 (可选)
    freq = (uint32_t)perfect_freq;
}

int main(void)
{
    char buf[160];

    SYSCFG_DL_init();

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
         *  3. 诊断
         * ========================================================= */
        uint32_t freq = gUGBW_FreqTable[gSweepIdx];
        uint32_t load = UGBW_ComputeLoad(freq);
        float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
        float fa = UGBW_ComputeAlias((float)freq, load);

        sprintf(buf, "#%2d f=%luHz L=%lu fs=%.1fkHz alias=%.1fkHz\r\n",
            gSweepIdx, (unsigned long)freq, (unsigned long)load,
            (double)fs / 1000.0, (double)fa / 1000.0);
        UART_putString(buf);

        /* =========================================================
         *  4. 推进扫频 — 注释掉, 仅测试 300kHz 欠采样
         * ========================================================= */
//        gSweepIdx++;
//        if (gSweepIdx >= UGBW_N_POINTS) {
//            gSweepIdx = 0;
//        }

        /* =========================================================
         *  5. 准备下一次采集: DDS→Timer→DMA→启动定时器 (固定300kHz)
         * ========================================================= */
        uint32_t load_before = DL_TimerA_getLoadValue(TIMER_0_INST);
        UGBW_prepNextPoint(0);  /* 固定 300kHz 欠采样测试 */
        uint32_t load_after = DL_TimerA_getLoadValue(TIMER_0_INST);
        sprintf(buf, "DIAG: load_before=%lu load_after=%lu expected=%lu\r\n",
            (unsigned long)load_before, (unsigned long)load_after, (unsigned long)load);
        UART_putString(buf);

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
