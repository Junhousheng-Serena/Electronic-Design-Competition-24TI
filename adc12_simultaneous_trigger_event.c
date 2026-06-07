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

#define APP_ADC12_0_READY (0x01)
#define APP_ADC12_1_READY (0x02)

/* ADC采集完成标志: 0=采集中, 1=采集完成 */
volatile uint8_t gADCDone;

/* 内部状态，记录两路ADC完成情况 */
volatile uint8_t gADCStat;

/* 通过UART阻塞发送字符串 */
static void UART_putString(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)(*str++));
    }
}

int main(void)
{
    uint32_t adc0Res;
    uint32_t adc1Res;
    char buf[48];

    SYSCFG_DL_init();

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    UART_putString("=== ADC Simultaneous Sampling ===\r\n");
    UART_putString("ADC0(PA25)  ADC1(PA17)\r\n");
    UART_putString("-------------------------\r\n");

    /* 首次触发 */
    gADCDone = 0;
    gADCStat = 0;
    DL_TimerG_setTimerCount(TIMER_0_INST, TIMER_0_INST_LOAD_VALUE);
    DL_TimerG_startCounter(TIMER_0_INST);

    while (1) {
        /* 等待两路ADC全部完成 */
        while (gADCDone == 0) {
            __WFE();
        }

        /* 停止两路ADC，进入数据处理 */
        DL_ADC12_disableConversions(ADC12_0_INST);
        DL_ADC12_disableConversions(ADC12_1_INST);

        /* 读取结果 */
        adc0Res = DL_ADC12_getMemResult(ADC12_0_INST, DL_ADC12_MEM_IDX_0);
        adc1Res = DL_ADC12_getMemResult(ADC12_1_INST, DL_ADC12_MEM_IDX_0);

        /* 串口打印原始ADC值 */
        sprintf(buf, "%5lu  %5lu\r\n",
                (unsigned long)adc0Res, (unsigned long)adc1Res);
        UART_putString(buf);

        /* 处理完毕，清除标志，重新开启ADC，触发下一次采样 */
        gADCDone = 0;
        gADCStat = 0;
        DL_ADC12_enableConversions(ADC12_0_INST);
        DL_ADC12_enableConversions(ADC12_1_INST);

        DL_TimerG_setTimerCount(TIMER_0_INST, TIMER_0_INST_LOAD_VALUE);
        DL_TimerG_startCounter(TIMER_0_INST);
    }
}

void ADC12_0_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED:
            gADCStat |= APP_ADC12_0_READY;
            if (gADCStat == (APP_ADC12_0_READY | APP_ADC12_1_READY)) {
                gADCDone = 1;
            }
            break;
        default:
            break;
    }
}

void ADC12_1_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_1_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED:
            gADCStat |= APP_ADC12_1_READY;
            if (gADCStat == (APP_ADC12_0_READY | APP_ADC12_1_READY)) {
                gADCDone = 1;
            }
            break;
        default:
            break;
    }
}
