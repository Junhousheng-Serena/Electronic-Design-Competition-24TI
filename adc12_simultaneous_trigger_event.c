/*
 * adc12_simultaneous_trigger_event.c — 三阶段级联测试
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │  上电                                                       │
 * │   │  继电器默认: SR 电路                                    │
 * │   ▼                                                         │
 * │  ┌──────────┐    继电器切换    ┌──────────┐                 │
 * │  │ PHASE_1  │ ──────────────→ │ PHASE_2  │                 │
 * │  │ 压摆率   │                  │ UGBW     │                 │
 * │  │ SR       │ ←────────────── │ 测带宽   │                 │
 * │  └──────────┘   继电器切回     └──────────┘                 │
 * │       │                             │                       │
 * │       │          ┌──────────┐      │                       │
 * │       └────────→ │ PHASE_3  │ ←───┘                       │
 * │        (TBD)     │ 静态功耗 │  (TBD)                       │
 * │                  └──────────┘                              │
 * └─────────────────────────────────────────────────────────────┘
 *
 * 当前激活: PHASE_SLEWRATE (单独测试压摆率)
 * UGBW 和静态功耗已封装完毕, 解注释即可级联
 *
 * 硬件拓扑:
 *   AD9910 DDS → 外部放大(>8V) → [继电器]
 *       ├─ SR 电路  → 待测运放 → ADC0 (过零点斜率测 SR)
 *       ├─ UGBW 电路 → 待测运放 → ADC1 (测幅求 -3dB)
 *       └─ 电流通路 → 取样电阻 → ADC0/ADC1 (静态功耗, TBD)
 *
 * 继电器:
 *   PA15 (swtich0) + PB14 (switch1) 同步 toggle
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

uint32_t freq;       /* 当前 DDS 频率, CCS 监视用 */
uint32_t load;       /* 当前 Timer LOAD, CCS 监视用 */

/* ---- vmeas 滑动平均器 ---- */
VMeasAvg_t gAvgCh0;
VMeasAvg_t gAvgCh1;

#define TIMER_CLK_HZ   32000000UL

/* ================================================================
 *  继电器控制
 *
 *  PA15 (swtich0) + PB14 (switch1) 同步 toggle
 *  上电默认: SR 电路
 *  toggle 后: UGBW 电路
 *  (静态功耗的继电器切换方式 TBD)
 * ================================================================ */
static bool gRelayIsSR = true;   /* 上电默认 SR 电路 */

static void Relay_toggle(void)
{
    DL_GPIO_togglePins(swtich0_PORT, swtich0_PIN_15_PIN);
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_3_PIN);
    gRelayIsSR = !gRelayIsSR;
}

/* ================================================================
 *  三阶段枚举
 * ================================================================ */
typedef enum {
    PHASE_SLEWRATE,     /* 压摆率         (上电默认) */
    PHASE_UGBW,         /* 单位增益带宽 */
    PHASE_STATIC_PWR    /* 静态功耗       (TBD) */
} TestPhase_t;

volatile TestPhase_t gPhase = PHASE_SLEWRATE;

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
 *  prepDMA: 配 DMA 准备触发, 不启动定时器 (三阶段共用)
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

    /* ---- AD9910 初始化 (CFR1[13]=1, 相位累加器自动清零) ---- */
    Init_ad9910();
    Write_Amplitude(450);   /* DDS 450mV, 经外部放大后 >8V 进运放 (SR 用) */
                                    /* UGBW 时改回 50mV */

    /* ---- DMA 源地址 (一次配置, 不变) ---- */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);

    /*
     * 上电: 继电器默认 SR 电路, 直接开始 SR 扫频
     * (后续级联时, UGBW/STATIC_PWR 模块在 phase_transition 中 init)
     */
    gPhase = PHASE_SLEWRATE;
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
         *  2. 读取当前阶段的频率/采样率参数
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
            /* STATIC_PWR: 无扫频, DDS=0, 采样率不重要 */
            freq_cur = 0;
            load_cur = TIMA0->COUNTERREGS.LOAD;
        }

        float fs_cur = (float)TIMER_CLK_HZ / (float)(load_cur + 1);
        gSampleRate  = (uint32_t)(fs_cur + 0.5f);
        freq = freq_cur;
        load = load_cur;

        /* ---- 打印 ADC0 原始波形 ---- */
        {
            char buf[128];
            for (int i = 0; i < ADC_BUF_SIZE; i++) {
                sprintf(buf, "%5u\r\n", (unsigned int)gADC0Buf[i]);
                UART_putString(buf);
            }
        }

        /* =========================================================
         *  3. VMeas 双通道测幅 (各阶段都需要)
         * ========================================================= */
        VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);

        /* ---- 更新通用调试变量 ---- */
        gVpp0       = r0.vpp;
        gVpp1       = r1.vpp;
        gFreq0_x100 = 0;
        gFreq1_x100 = (uint32_t)((float)freq_cur / 100.0f + 0.5f);

        /* =========================================================
         *  4. 当前阶段处理
         * ========================================================= */
        bool phase_done = false;

        /* ---- 4a. 压摆率 (当前激活, 单通道 ADC0) ---- */
        if (gPhase == PHASE_SLEWRATE) {
            char srMsg[160];
            phase_done = SlewRate_Process(gADC0Buf, ADC_BUF_SIZE,
                                          &r0, gSampleRate,
                                          &gSR0_x100,
                                          srMsg, sizeof(srMsg));
            if (srMsg[0] != '\0') {
                UART_putString(srMsg);
            }
        }
        /* ---- 4b. 单位增益带宽 (解注释即激活) ---- */
        // else if (gPhase == PHASE_UGBW) {
        //     char ugbwMsg[160];
        //     phase_done = UGBW_Process(&r1, ugbwMsg, sizeof(ugbwMsg));
        //     if (ugbwMsg[0] != '\0') {
        //         UART_putString(ugbwMsg);
        //     }
        // }
        /* ---- 4c. 静态功耗 (TBD, 解注释时需同时恢复 char buf[160]) ---- */
        // else if (gPhase == PHASE_STATIC_PWR) {
        //     float rShunt = 30.0f;
        //     float gain   = 600.0f;
        //     float vccP   = 12.0f;
        //     float vccN   = 12.0f;
        //
        //     gIccP_uA = StaticPwr_LSBtoIcc(r0.vdc, rShunt, gain, 3.3f, 12);
        //     gIccN_uA = StaticPwr_LSBtoIcc(r1.vdc, rShunt, gain, 3.3f, 12);
        //     gPwr_uWp  = StaticPwr_computePower(gIccP_uA, vccP);
        //     gPwr_uWn  = StaticPwr_computePower(gIccN_uA, vccN);
        //     gPwr_uW   = gPwr_uWp + gPwr_uWn;
        //
        //     sprintf(buf,
        //         "## PWR: Icc+=%luuA Icc-=%luuA "
        //         "P+=%luuW P-=%luuW Ptot=%luuW\r\n",
        //         (unsigned long)gIccP_uA, (unsigned long)gIccN_uA,
        //         (unsigned long)gPwr_uWp, (unsigned long)gPwr_uWn,
        //         (unsigned long)gPwr_uW);
        //     UART_putString(buf);
        //
        //     phase_done = true;  /* 单次测量即完成, 进入下一阶段 */
        // }

        /* =========================================================
         *  5. 阶段切换 (完全体级联, 当前仅 SR 自循环)
         *
         *  完全体逻辑 (解注释后生效):
         *    SR 完成 → toggle 继电器 → UGBW 电路 → UGBW 扫频
         *    UGBW 完成 → (TBD) → 静态功耗
         *    静态功耗完成 → toggle 继电器 → SR 电路 → SR 扫频
         * ========================================================= */
        if (phase_done) {
            /*
             * ==== 完全体级联 (解注释即生效) ====
             *
             * if (gPhase == PHASE_SLEWRATE) {
             *     // SR 完成 → 切到 UGBW 电路
             *     Relay_toggle();
             *     gPhase = PHASE_UGBW;
             *     UGBW_ScanInit();
             *     UART_putString(">>> SWITCH: SR → UGBW\r\n");
             * }
             * else if (gPhase == PHASE_UGBW) {
             *     // UGBW 完成 → 静态功耗 (继电器切换方式 TBD)
             *     // Relay_toggle();  // 可能切换或不切换, TBD
             *     gPhase = PHASE_STATIC_PWR;
             *     UART_putString(">>> SWITCH: UGBW → STATIC_PWR\r\n");
             * }
             * else if (gPhase == PHASE_STATIC_PWR) {
             *     // 静态功耗完成 → 切回 SR 电路
             *     Relay_toggle();
             *     gPhase = PHASE_SLEWRATE;
             *     SlewRate_Init();
             *     UART_putString(">>> SWITCH: STATIC_PWR → SR\r\n");
             * }
             */

            /* 当前: SR 自循环 (Process 内部已重置状态, 无需额外动作) */
            UART_putString(">>> SR loop restart\r\n");
        }

        /* =========================================================
         *  6. 准备下一次采集
         * ========================================================= */
        if (gPhase == PHASE_SLEWRATE) {
            SlewRate_prepNextPoint(SlewRate_getCurrIdx());
        } else if (gPhase == PHASE_UGBW) {
            UGBW_prepNextPoint(UGBW_getCurrIdx());
        }
        /* STATIC_PWR: 无扫频, 不 prep (或保持当前 Timer 配置) */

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
