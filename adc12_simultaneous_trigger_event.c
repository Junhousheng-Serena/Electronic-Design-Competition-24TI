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

#define ADC_BUF_SIZE 1024

/*
 * DMA 搬运缓冲区：定时器每 0.5us 触发一次 ADC 转换
 * 转换完成 → ADC 硬件触发 DMA → DMA 搬运一个 half-word 到缓冲区
 * 搬满 1024 个采样后触发 DMA_DONE 中断
 */
uint16_t gADC0Buf[ADC_BUF_SIZE];
uint16_t gADC1Buf[ADC_BUF_SIZE];

/* 采集完成标志: bit0=ADC0 DMA完成, bit1=ADC1 DMA完成 */
volatile uint8_t gADCDone;

/* 通过UART阻塞发送字符串 */
static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

int main(void)
{
    char buf[48];

    SYSCFG_DL_init();

    /*
     * TODO: syscfg 生成的定时器配置 .startTimer = DL_TIMER_STOP，
     * 需要手动启动。DMA 无独立电源控制，始终可用。
     */
    DL_TimerA_startCounter(TIMER_0_INST);

    /* 配置 DMA 源地址（ADC 结果寄存器）和目标地址（缓冲区） */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)gADC0Buf);

    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)gADC1Buf);

    /* 使能 ADC DMA 转换完成后中断 (DMA_DONE) */
    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    UART_putString("=== ADC DMA 2Msps Sync Sampling ===\r\n");
    UART_putString("ADC0(PA25)  ADC1(PA17)\r\n");
    UART_putString("-----------------------------\r\n");

    gADCDone = 0;

    /* 使能 DMA 通道，开始搬运。定时器和 ADC 均由 SYSCFG_DL_init 启动 */
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);

    while (1) {
        /* 等待两路 DMA 都搬完 1024 个采样 */
        while (gADCDone != 0x03) {
            __WFE();
        }

        /* 打印前几个采样，方便验证 */
        for (int i = 0; i < 1024; i++) {
            sprintf(buf, "%5u,%5u\r\n", gADC0Buf[i], gADC1Buf[i]);
            UART_putString(buf);
        }
        UART_putString("---\r\n");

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
