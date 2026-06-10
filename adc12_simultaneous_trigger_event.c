/*
 * adc12_simultaneous_trigger_event.c — UGBW 逐点扫频测试
 *
 * [测试模式] 固定 100kHz 输出, fs = f*25/26, 验证欠采样波形
 *
 * 采样率:
 *   UGBW 扫频: 欠采样, 由频率表逐点决定
 *   默认: 1MHz (LOAD=3), 留给后续其他指标测量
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

int main(void)
{
    char buf[160];

    /* ---- 最简单测试: f=100kHz, fs=1MHz (Nyquist, LOAD=31) ---- */
    const uint32_t testFreq = 100000UL;
    const uint32_t load     = 31UL;  /* fs = 32M/32 = 1MHz, 每周期 10 点 */

    SYSCFG_DL_init();

    /* ---- 重配 ADC 为高速采样 ---- */
    /* 默认: ULPCLK/8=4MHz, sampleTime=100cycle=25μs → 最大 ~35kHz
     * 改为: ULPCLK/1=32MHz, sampleTime=4cycle=125ns → 最大 ~1.8MHz */
    {
        const DL_ADC12_ClockConfig adcFastCfg = {
            .clockSel    = DL_ADC12_CLOCK_ULPCLK,
            .divideRatio = DL_ADC12_CLOCK_DIVIDE_1,
            .freqRange   = DL_ADC12_CLOCK_FREQ_RANGE_24_TO_32,
        };
        DL_ADC12_setClockConfig(ADC12_0_INST,
            (DL_ADC12_ClockConfig *)&adcFastCfg);
        DL_ADC12_setClockConfig(ADC12_1_INST,
            (DL_ADC12_ClockConfig *)&adcFastCfg);
    }
    DL_ADC12_setSampleTime0(ADC12_0_INST, 4);  /* 4 cycle @32MHz = 125ns */
    DL_ADC12_setSampleTime0(ADC12_1_INST, 4);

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

    /* 诊断信息 */
    {
        float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
        float fa = UGBW_ComputeAlias((float)testFreq, load);
        sprintf(buf,
            "=== FIXED TEST: f=%luHz fs=%.1fkHz alias=%.1fkHz L=%lu ===\r\n",
            (unsigned long)testFreq, (double)fs / 1000.0,
            (double)fa / 1000.0, (unsigned long)load);
        UART_putString(buf);
    }

    /* 输出 100kHz, 1MHz 采样 (LOAD=31, Nyquist) */
    Freq_convert((float)testFreq);
    AD9910_Delay_ms(10);
    DL_TimerA_setLoadValue(TIMER_0_INST, load);
    AD9910_Delay_ms(10);

    UGBW_prepDMA();
    DL_TimerA_startCounter(TIMER_0_INST);

    while (1) {
        /* ---- 等 DMA 完成 → 停定时器 ---- */
        while (gADCDone != 0x03) {
            __WFE();
        }
        DL_TimerA_stopCounter(TIMER_0_INST);
        gTick++;

        /* ---- 打印 ADC1 原始波形 ---- */
        for (int i = 0; i < ADC_BUF_SIZE; i++) {
            sprintf(buf, "%5u\r\n", (unsigned int)gADC1Buf[i]);
            UART_putString(buf);
        }

        /* ---- 诊断 ---- */
        {
            float fs = (float)TIMER_CLK_HZ / (float)(load + 1);
            float fa = UGBW_ComputeAlias((float)testFreq, load);
            VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);

            sprintf(buf,
                "#%lu f=%luHz Vpp=%uLSB dc=%.0fLSB "
                "fs=%.1fkHz a=%.1fkHz L=%lu\r\n",
                (unsigned long)gTick, (unsigned long)testFreq,
                (unsigned int)r1.vpp, (double)r1.vdc,
                (double)fs / 1000.0, (double)fa / 1000.0,
                (unsigned long)load);
            UART_putString(buf);
        }

        /* 下一轮 (频率/LOAD 不变, 只重配 DMA) */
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
