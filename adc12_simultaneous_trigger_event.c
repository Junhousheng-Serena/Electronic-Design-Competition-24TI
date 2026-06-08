/*
 * Copyright (c) 2020, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON THE ANY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include <stdio.h>
#include "vmeas.h"

/*
 * ============================================================================
 * 动态采样率 + 欠采样测频
 *
 * 原理:
 *   定时器 → EVENT 触发 ADC → DMA 搬运 1024 个采样 → DMA_DONE 中断
 *   定时器时钟 = BUSCLK / (DIV_8 * (prescale+1)) = 32MHz / 8 = 4MHz
 *   采样率 fs = 4MHz / (LOAD + 1)
 *
 * 策略:
 *   - f_signal < fs/2  (Nyquist 以下): 直采。如果每 buffer 中周期太少
 *     (< 3 个)，则降低采样率以获得更多周期用于过零检测。
 *   - f_signal > fs/2  (Nyquist 以上): 欠采样。保持在最高采样率，
 *     过零检测测到的 f_aliased 在 [0, fs/2] 范围内。
 *     真实频率 = N * fs ± f_aliased，需结合扫频上下文中 N 的估值。
 *
 * 调试变量（CCS Debug 视图直接观察）:
 *   gFreq0_x100   ADC0 频率, Hz × 100
 *   gFreq1_x100   ADC1 频率, Hz × 100
 *   gVpp0, gVpp1  峰峰值
 *   gSampleRate   当前采样率 Hz
 *   gSampMode     0=直采, 1=欠采样
 * ============================================================================
 */

#define ADC_BUF_SIZE 1024

/* ---- DMA 缓冲区 ---- */
uint16_t gADC0Buf[ADC_BUF_SIZE];
uint16_t gADC1Buf[ADC_BUF_SIZE];

/* 采集完成标志: bit0=ADC0 DMA完成, bit1=ADC1 DMA完成 */
volatile uint8_t gADCDone;

/* ---- 调试变量（CCS Debug 视图直接观察） ---- */
volatile uint32_t gFreq0_x100 = 0;   /* ADC0 频率, Hz×100 */
volatile uint32_t gFreq1_x100 = 0;   /* ADC1 频率, Hz×100 */
volatile uint32_t gVpp0      = 0;    /* ADC0 峰峰值 */
volatile uint32_t gVpp1      = 0;    /* ADC1 峰峰值 */
volatile uint32_t gSampleRate = 0;   /* 当前采样率 Hz */
volatile uint8_t  gSampMode  = 0;    /* 0=直采, 1=欠采样 */
volatile uint32_t gTick      = 0;    /* 采集轮次计数 */

/* ---- vmeas 滑动平均器 ---- */
VMeasAvg_t gAvgCh0;
VMeasAvg_t gAvgCh1;

/* ---- 采样率档位 ---- */
#define SRATE_MAX      100000UL  /* 100k — 最高（当前 TIMER/AFE 上限） */
#define SRATE_HIGH      50000UL
#define SRATE_MEDIUM    20000UL
#define SRATE_LOW       10000UL
#define SRATE_MIN        2000UL

/* 定时器时钟 Hz（BUSCLK 32M / DIV_8） */
#define TIMER_CLK_HZ   4000000UL

static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

/* ----------------------------------------------------------------
 * 过零检测测频（上升沿，线性插值）
 *   buf  : 采样缓冲区
 *   n    : 缓冲区长度
 *   fs   : 采样率 Hz
 *   返回 : 信号频率 Hz×100，0 表示周期不够
 *
 * 注意：当 fs < 2 × f_signal 时（欠采样），返回值是混叠频率
 *       f_aliased ∈ [0, fs/2]。
 * ---------------------------------------------------------------- */
static uint32_t measureFreq(const uint16_t *buf, int n, uint32_t fs)
{
    int i;
    uint32_t sum = 0;
    uint16_t dc;
    int edgeCount = 0;
    int firstEdge = 0, lastEdge = 0;

    /* 直流分量 */
    for (i = 0; i < n; i++) {
        sum += buf[i];
    }
    dc = (uint16_t)(sum / n);

    /* 上升沿过零点检测 */
    for (i = 1; i < n; i++) {
        if (buf[i - 1] < dc && buf[i] >= dc) {
            if (edgeCount == 0) {
                firstEdge = i * 100;  /* 精度 ×100 */
            }
            lastEdge = i * 100;
            edgeCount++;
        }
    }

    if (edgeCount < 3) {
        return 0;
    }

    /* f = (edges-1) * fs * 100 / (lastEdge - firstEdge)  单位: Hz×100 */
    return ((uint32_t)(edgeCount - 1) * fs * 100UL)
           / (uint32_t)(lastEdge - firstEdge);
}

/* ----------------------------------------------------------------
 * 峰峰值测量
 * ---------------------------------------------------------------- */
static uint16_t measureVpp(const uint16_t *buf, int n)
{
    uint16_t vmin = 4095, vmax = 0;
    int i;

    for (i = 0; i < n; i++) {
        if (buf[i] < vmin) vmin = buf[i];
        if (buf[i] > vmax) vmax = buf[i];
    }

    return vmax - vmin;
}

/* ----------------------------------------------------------------
 * 动态调整采样率
 *
 *   f_x100 : 当前测到的（可能混叠的）频率 Hz×100
 *   返回   : 是否调整了采样率
 *
 * 规则：保证每 buffer 至少包含 3 个信号周期用于过零检测。
 *   periods = f * N / fs
 *   若 periods < 3，降低采样率（增大 LOAD）。
 *   若 periods > 20 且当前非最高速率，尝试恢复更高采样率。
 * ---------------------------------------------------------------- */
static uint8_t adjustSampleRate(uint32_t f_x100)
{
    uint32_t f_hz = f_x100 / 100;  /* 近似，够用了 */
    uint32_t periods;
    uint32_t newLoad;
    int changed = 0;

    if (f_hz == 0 || gSampleRate == 0) {
        /* 没测到信号，保持当前采样率 */
        return 0;
    }

    periods = (f_hz * ADC_BUF_SIZE) / gSampleRate;

    if (periods < 3) {
        /* 周期太少，降低采样率到原来的 1/2 ~ 1/5 */
        uint32_t targetRate = (f_hz * ADC_BUF_SIZE) / 10;  /* 目标 10 周期 / buffer */
        if (targetRate < SRATE_MIN) targetRate = SRATE_MIN;
        if (targetRate < gSampleRate / 2) {
            /* 只在大幅降低时才调整，避免频繁抖动 */
            uint32_t load = TIMER_CLK_HZ / targetRate;
            if (load > 0) load--;
            if (load < 39)  load = 39;   /* 不低于最高速率 */
            if (load > 0xFFFF) load = 0xFFFF;

            DL_TimerA_stopCounter(TIMER_0_INST);
            DL_TimerA_setLoadValue(TIMER_0_INST, (uint16_t)load);
            DL_TimerA_startCounter(TIMER_0_INST);

            gSampleRate = TIMER_CLK_HZ / (load + 1);
            changed = 1;
        }
    } else if (periods > 20 && gSampleRate < SRATE_MAX) {
        /* 周期充足，尝试恢复到最高采样率 */
        DL_TimerA_stopCounter(TIMER_0_INST);
        DL_TimerA_setLoadValue(TIMER_0_INST, 39);  /* 100kHz */
        DL_TimerA_startCounter(TIMER_0_INST);

        gSampleRate = SRATE_MAX;
        changed = 1;
    }

    return changed;
}

int main(void)
{
    char buf[64];
    uint32_t f0, f1;

    SYSCFG_DL_init();

    /* 手动启动定时器（syscfg 生成的配置 .startTimer = DL_TIMER_STOP） */
    DL_TimerA_startCounter(TIMER_0_INST);

    /* 当前定时器 LOAD=39 → fs = 4M/40 = 100kHz */
    gSampleRate = SRATE_MAX;

    /* 配置 DMA 源地址（ADC 结果寄存器）和目标地址（缓冲区） */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)gADC0Buf);

    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)gADC1Buf);

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    UART_putString("=== Dynamic SR + Undersampling ===\r\n");

    /* 初始化 vmeas 滑动平均器 (VRef=3.3V, 12-bit ADC) */
    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    gADCDone = 0;
    gSampMode = 0;

    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);

    while (1) {
        /* 等待两路 DMA 搬完 1024 个采样 */
        while (gADCDone != 0x03) {
            __WFE();
        }

        gTick++;

        /* 测量频率和峰峰值（注意：欠采样时返回的是混叠频率） */
        f0 = measureFreq(gADC0Buf, ADC_BUF_SIZE, gSampleRate);
        f1 = measureFreq(gADC1Buf, ADC_BUF_SIZE, gSampleRate);

        gFreq0_x100 = f0;
        gFreq1_x100 = f1;

        /* ---- vmeas 测幅 + 滑动平均 ---- */
        {
            VMeasResult_t raw0, raw1, out0, out1;
            raw0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
            raw1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);
            VMeasAvg_Update(&gAvgCh0, &raw0, &out0);
            VMeasAvg_Update(&gAvgCh1, &raw1, &out1);

            gVpp0 = out0.vpp;   /* 最近 8 次平均 Vpp */
            gVpp1 = out1.vpp;
        }

        /* 判断采样模式 */
        if (f0 > 0) {
            uint32_t f0_hz = f0 / 100;
            gSampMode = (f0_hz >= gSampleRate / 3) ? 1 : 0;
        }

        /* 串口输出概要（每 10 轮打印一次） */
        if ((gTick % 10) == 0) {
            uint32_t mV0 = (uint32_t)gVpp0 * 3300U / 4096U;
            uint32_t mV1 = (uint32_t)gVpp1 * 3300U / 4096U;
            sprintf(buf, "#%5lu fs=%5luHz | "
                    "CH0: F=%5lu.%02luHz Vpp=%4uLSB(%4lumV) | "
                    "CH1: F=%5lu.%02luHz Vpp=%4uLSB(%4lumV) | mode=%d\r\n",
                    gTick, gSampleRate,
                    f0 / 100, f0 % 100, gVpp0, mV0,
                    f1 / 100, f1 % 100, gVpp1, mV1,
                    gSampMode);
            UART_putString(buf);
        }

        /* 动态调整采样率（基于 ADC0 通道） */
        adjustSampleRate(f0);

        /* 重新配置 DMA，准备下一轮 */
        gADCDone = 0;

        DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
        DL_DMA_disableChannel(DMA, DMA_CH1_CHAN_ID);

        DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)gADC0Buf);
        DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)gADC1Buf);
        DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_BUF_SIZE);
        DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, ADC_BUF_SIZE);

        DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
        DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);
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
