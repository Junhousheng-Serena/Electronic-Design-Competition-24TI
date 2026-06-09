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
volatile uint32_t gFreq0_x100 = 0;   /* ADC0 频率, Hz×100 */
volatile uint32_t gFreq1_x100 = 0;   /* ADC1 频率, Hz×100 */
volatile uint32_t gVpp0      = 0;    /* ADC0 峰峰值 */
volatile uint32_t gVpp1      = 0;    /* ADC1 峰峰值 */
volatile uint32_t gSR0_x100  = 0;    /* ADC0 压摆率 V/μs×100 */
volatile uint32_t gSR1_x100  = 0;    /* ADC1 压摆率 V/μs×100 */
volatile uint32_t gIccP_uA    = 0;    /* ICC+ μA */
volatile uint32_t gIccN_uA    = 0;    /* ICC- μA */
volatile uint32_t gPwr_uWp     = 0;    /* 静态功耗 μW */
volatile uint32_t gPwr_uWn     = 0;    /* 静态功耗 μW */
volatile uint32_t gPwr_uW     = 0;    /* 静态功耗 μW */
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

int main(void)
{
    char buf[128];

    SYSCFG_DL_init();

    /* ---- AD9910 初始化 + 测试信号 ---- */
    Init_ad9910();
    Freq_convert(10000);         /* 10kHz 正弦 */
    Write_Amplitude(0);        /* 200mVpp */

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

    UART_putString("=== AD9910 + Dual ADC + VMeas + SR ===\r\n");

    /* 初始化 vmeas 滑动平均器 (VRef=3.3V, 12-bit ADC) */
    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    /* ---- UGBW 测量 (单位增益带宽) ---- */
    {
        UGBW_Result_t ugbw;
        UGBW_Measure(&ugbw);

        /* 恢复默认状态: 采样率 100kHz + DDS 10kHz */
        UGBW_RestoreSampleRate();
        Freq_convert(10000);

        if (ugbw.f_ugbw > 0.0f) {
            sprintf(buf, "UGBW: %.0f Hz | lo=%luHz(g=%.3f) hi=%luHz(g=%.3f) | n=%lu\r\n",
                    (double)ugbw.f_ugbw,
                    (unsigned long)ugbw.f_lo, (double)ugbw.gain_lo,
                    (unsigned long)ugbw.f_hi, (double)ugbw.gain_hi,
                    (unsigned long)ugbw.n_measured);
        } else if (ugbw.n_measured > 0) {
            sprintf(buf, "UGBW: > %lu Hz (-3dB not reached, swept %lu pts)\r\n",
                    (unsigned long)UGBW_FREQ_MAX, (unsigned long)ugbw.n_measured);
        } else {
            UART_putString("UGBW: NO SIGNAL\r\n");
            buf[0] = '\0';
        }
        if (buf[0] != '\0') {
            UART_putString(buf);
        }
    }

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

        // for (int i = 0; i < 1024; i++) {
        //     sprintf(buf, "%5u,%5u\r\n", gADC0Buf[i], gADC1Buf[i]);
        //     UART_putString(buf);
        // }
        
        /* ---- vmeas 测幅 + 滑动平均 + 静态功耗 ---- */
        {
            VMeasResult_t raw0, raw1, out0, out1;
            raw0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
            raw1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);
            //滑动平均，平滑跳动
            VMeasAvg_Update(&gAvgCh0, &raw0, &out0);
            VMeasAvg_Update(&gAvgCh1, &raw1, &out1);

            gVpp0 = out0.vpp;
            gVpp1 = out1.vpp;

            /* 静态功耗: DC均值→ICC */
            {
                float rShunt = 30.0f;
                float gain   = 600.0f;
                float vccP   = 12.0f;
                float vccN   = 12.0f;

                gIccP_uA = StaticPwr_LSBtoIcc(raw0.vdc, rShunt, gain,
                                               3.3f, 12);
                gIccN_uA = StaticPwr_LSBtoIcc(raw1.vdc, rShunt, gain,
                                               3.3f, 12);
                gPwr_uWp  = StaticPwr_computePower(gIccP_uA, vccP);
                gPwr_uWn  = StaticPwr_computePower(gIccP_uA, vccN);
                gPwr_uW  = gPwr_uWp+ gPwr_uWn;
            }

            /* ---- 压摆率 (过零点斜率法) ---- */
            {
                uint32_t slope0 = SlewRate_zeroCrossSlope(gADC0Buf,
                                        ADC_BUF_SIZE, raw0.vdc);
                uint32_t slope1 = SlewRate_zeroCrossSlope(gADC1Buf,
                                        ADC_BUF_SIZE, raw1.vdc);
                gSR0_x100 = SlewRate_slopeToSR(slope0, gSampleRate, 3.3f, 12);
                gSR1_x100 = SlewRate_slopeToSR(slope1, gSampleRate, 3.3f, 12);
            }
        }

        /* 串口输出概要（每 10 轮打印一次） */
        if ((gTick % 10) == 0) {
            uint32_t mV0 = (uint32_t)gVpp0 * 3300U / 4096U;
            uint32_t mV1 = (uint32_t)gVpp1 * 3300U / 4096U;
            sprintf(buf, "#%5u fs=%5uHz | "
                    "CH0: Vpp=%4uLSB(%4umV) SR=%3u.%02u | "
                    "CH1: Vpp=%4uLSB(%4umV) SR=%3u.%02u | "
                    "ICCp=%uuA ICCn=%uuA P=%uuW\r\n",
                    (unsigned int)gTick, (unsigned int)gSampleRate,
                    (unsigned int)gVpp0, (unsigned int)mV0,
                    (unsigned int)(gSR0_x100 / 100), (unsigned int)(gSR0_x100 % 100),
                    (unsigned int)gVpp1, (unsigned int)mV1,
                    (unsigned int)(gSR1_x100 / 100), (unsigned int)(gSR1_x100 % 100),
                    (unsigned int)gIccP_uA, (unsigned int)gIccN_uA, (unsigned int)gPwr_uW);
            UART_putString(buf);
        }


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
