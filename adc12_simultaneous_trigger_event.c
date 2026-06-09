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

/* 定时器时钟 Hz（BUSCLK 32M / DIV_8） */
#define TIMER_CLK_HZ   4000000UL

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
 * 在定时器启动前配好 DMA (保证本次触发→本次数据)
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

    SYSCFG_DL_init();

    /* ---- AD9910 初始化 ---- */
    Init_ad9910();
    Write_Amplitude(500);        /* 200mVpp */

    /* ---- DMA 源地址 (一次配置, 不变) ---- */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    UART_putString("=== UGBW Sweep Test (per-point raw ADC dump) ===\r\n");

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    /* ---- 生成频率表 ---- */
    UGBW_GenFreqTable();

    while (1) {
        UGBW_FreqPoint_t fp = UGBW_GetFreqPoint(gSweepIdx);

        /* =========================================================
         *  1. 切 DDS 频率
         * ========================================================= */
        Freq_convert((float)fp.freq);
        AD9910_Delay_ms(1);

        /* =========================================================
         *  2. 配 DMA → 启动定时器 → 等 DMA 完成
         *     (顺序必须 DMA 先就绪, 再启动触发源)
         * ========================================================= */
        UGBW_prepDMA();
        UGBW_SetTimerPeriod(fp.load);
        AD9910_Delay_ms(1);

        while (gADCDone != 0x03) {
            __WFE();
        }

        gTick++;

        /* =========================================================
         *  3. 打印 ADC1 原始波形 (一行一个采样值, 看欠采样效果)
         * ========================================================= */
        for (int i = 0; i < ADC_BUF_SIZE; i++) {
            sprintf(buf, "%5u\r\n", (unsigned int)gADC1Buf[i]);
            UART_putString(buf);
        }

        /* =========================================================
         *  4. VMeas 测幅
         * ========================================================= */
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);

        float fs = (float)TIMER_CLK_HZ / (float)(fp.load + 1);
        float fa = UGBW_ComputeAlias((float)fp.freq, fp.load);

        /* =========================================================
         *  5. 扫频状态机
         * ========================================================= */
        if (gSweepPhase == UGBW_PHASE_REF) {
            /* ---------- 参考幅值 ---------- */
            if (r1.vpp > 0) {
                gVppRef    = (float)r1.vpp;
                gPrevGain  = 1.0f;
                gPrevFreq  = fp.freq;
                gSweepPhase = UGBW_PHASE_SWEEP;
                gSweepIdx   = 1;

                sprintf(buf,
                    "## REF: f=%luHz Vpp_ref=%.0fLSB fs=%.0fkHz alias=%.0fkHz\r\n",
                    (unsigned long)fp.freq, (double)gVppRef,
                    (double)fs / 1000.0, (double)fa / 1000.0);
                UART_putString(buf);
            } else {
                UART_putString("## ERR: no signal at ref freq!\r\n");
            }
        } else {
            /* ---------- 扫频 ---------- */
            float gain_norm;
            if (r1.vpp > 0 && gVppRef > 1.0f) {
                gain_norm = (float)r1.vpp / gVppRef;
            } else {
                gain_norm = gPrevGain;
            }

            gSampleRate = (uint32_t)(fs + 0.5f);

            sprintf(buf,
                "#%2d f=%6luHz Vpp=%4uLSB g=%.4f fs=%.0fkHz a=%.0fkHz L=%lu\r\n",
                gSweepIdx, (unsigned long)fp.freq,
                (unsigned int)r1.vpp, (double)gain_norm,
                (double)fs / 1000.0, (double)fa / 1000.0,
                (unsigned long)fp.load);
            UART_putString(buf);

            /* -3dB 检测 */
            if (gain_norm < 0.707f && gPrevGain >= 0.707f && gSweepIdx > 0) {
                float f_ugbw;
                if (gain_norm < gPrevGain) {
                    float t = (0.707f - gPrevGain) / (gain_norm - gPrevGain);
                    f_ugbw = (float)gPrevFreq
                           + t * (float)(fp.freq - gPrevFreq);
                } else {
                    f_ugbw = (float)gPrevFreq;
                }
                sprintf(buf,
                    ">>> -3dB @ %.0f Hz | lo=%luHz(g=%.3f) hi=%luHz(g=%.3f) <<<\r\n",
                    (double)f_ugbw,
                    (unsigned long)gPrevFreq, (double)gPrevGain,
                    (unsigned long)fp.freq, (double)gain_norm);
                UART_putString(buf);

                /* 重来 */
                gSweepPhase = UGBW_PHASE_REF;
                gSweepIdx   = 0;
            } else {
                gPrevGain = gain_norm;
                gPrevFreq = fp.freq;
                gSweepIdx++;

                if (gSweepIdx >= UGBW_N_POINTS) {
                    UART_putString(
                        ">>> -3dB NOT REACHED (>2MHz), restart <<<\r\n");
                    gSweepPhase = UGBW_PHASE_REF;
                    gSweepIdx   = 0;
                }
            }
        }

        /* ---- 静态功耗: DC均值→ICC (测试期间注释) ---- */
        // {
        //     float rShunt = 30.0f;
        //     float gain   = 600.0f;
        //     float vccP   = 12.0f;
        //     float vccN   = 12.0f;
        //
        //     VMeasResult_t raw0, raw1;
        //     raw0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        //     raw1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);
        //
        //     gIccP_uA = StaticPwr_LSBtoIcc(raw0.vdc, rShunt, gain,
        //                                    3.3f, 12);
        //     gIccN_uA = StaticPwr_LSBtoIcc(raw1.vdc, rShunt, gain,
        //                                    3.3f, 12);
        //     gPwr_uWp  = StaticPwr_computePower(gIccP_uA, vccP);
        //     gPwr_uWn  = StaticPwr_computePower(gIccN_uA, vccN);
        //     gPwr_uW   = gPwr_uWp + gPwr_uWn;
        // }

        /* ---- 压摆率 (过零点斜率法) (测试期间注释) ---- */
        // {
        //     VMeasResult_t raw0, raw1;
        //     raw0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        //     raw1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);
        //
        //     uint32_t slope0 = SlewRate_zeroCrossSlope(gADC0Buf,
        //                             ADC_BUF_SIZE, raw0.vdc);
        //     uint32_t slope1 = SlewRate_zeroCrossSlope(gADC1Buf,
        //                             ADC_BUF_SIZE, raw1.vdc);
        //     gSR0_x100 = SlewRate_slopeToSR(slope0, gSampleRate, 3.3f, 12);
        //     gSR1_x100 = SlewRate_slopeToSR(slope1, gSampleRate, 3.3f, 12);
        // }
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
