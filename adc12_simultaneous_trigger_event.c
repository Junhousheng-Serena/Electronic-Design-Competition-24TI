/*
 * adc12_simultaneous_trigger_event.c — 三阶段串行测试
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │  上电 → PHASE_1 SR (450mV) → PHASE_2 功耗 (0mV) → PHASE_3 UGBW (50mV)
 * │    ↑                                                      │
 * │    └──────────────── 循环 ────────────────────────────────┘
 * │
 * │  ADC0: 静态功耗取样  (PHASE_2 采集)
 * │  ADC1: SR / UGBW     (PHASE_1/3 采集)
 * │
 * │  继电器 PA15+PB3+PB2: 同时 toggle, 切换 SR电路 ↔ UGBW电路
 * │  (静态功耗阶段的继电器状态 TBD)
 * │
 * │  DDS:  SR=450mV  |  功耗=0mV  |  UGBW=50mV
 * └─────────────────────────────────────────────────────────────┘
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

/* ---- 调试变量 ---- */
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

VMeasAvg_t gAvgCh0;
VMeasAvg_t gAvgCh1;

#define TIMER_CLK_HZ   32000000UL

/* ================================================================
 *  继电器 — PA15 + PB3 + PB2 同步 toggle
 * ================================================================ */
static void Relay_toggle(void)
{
    DL_GPIO_togglePins(swtich0_PORT, swtich0_PIN_15_PIN);    /* PA15 */
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_3_PIN);     /* PB3  */
    DL_GPIO_togglePins(switch1_PORT, switch1_PIN_2_PIN);     /* PB2  */
}

/* ================================================================
 *  三阶段枚举
 * ================================================================ */
typedef enum {
    PHASE_SLEWRATE,     /* 压摆率   DDS=450mV, ADC1, 扫频 */
    PHASE_STATIC_PWR,   /* 静态功耗 DDS=0mV,   ADC0+ADC1, 单次 */
    PHASE_UGBW          /* 增益带宽 DDS=50mV,  ADC1, 扫频 */
} TestPhase_t;

volatile TestPhase_t gPhase = PHASE_SLEWRATE;

/* 静态功耗参数 */
#define PWR_RSHUNT  30.0f
#define PWR_GAIN    25.0f
#define PWR_VCCP    12.0f
#define PWR_VCCN    12.0f

/* 三项滑动平均 */
SlidingAvg_t gSRAvg, gPwrAvg, gBWAvg;
uint32_t gSR_smoothed = 0;   /* 平滑后 SR ×100     */
uint32_t gPwrSmoothed = 0;   /* 平滑后总功耗 uW     */
uint32_t gBW_smoothed = 0;   /* 平滑后带宽 Hz       */

/* UGBW / SR 默认采样率 — 在各自 prepNextPoint 中覆写 */
#define PWR_SAMPLE_LOAD  15UL    /* 静态功耗阶段用固定 2MHz */

/* ---- 串口屏接收命令 ---- */
#define RX_BUF_MAX 32
static volatile char    gRxBuf[RX_BUF_MAX];
static volatile uint8_t gRxLen      = 0;
static volatile uint8_t gCmdMeasure = 0;   /* 收到 'G' */
static volatile uint8_t gCmdFrame   = 0;   /* 收到 0xFF, 一帧就绪 */

/* ---- 手动信号源 ---- */
static uint32_t gManualAmp_mV  = 50;     /* 上电默认 50mV  */
static uint32_t gManualFreq_Hz = 1000;   /* 上电默认 1kHz  */

/* ================================================================
 *  UART / 串口屏
 * ================================================================ */
static void UART_putByte(uint8_t b)
{
    DL_UART_Main_transmitDataBlocking(UART_0_INST, b);
}

static void UART_putString(const char *str)
{
    while (*str) {
        UART_putByte((uint8_t)(*str++));
    }
}

/* 发送一条 TJC 指令 (自动补 0xFF 0xFF 0xFF 结尾) */
static void Screen_send(const char *s)
{
    UART_putString(s);
    UART_putByte(0xFF);
    UART_putByte(0xFF);
    UART_putByte(0xFF);
}

/* 应用手动信号源到 AD9910 */
static void applyManualSource(void)
{
    if (gManualFreq_Hz > 0) {
        Freq_convert((float)gManualFreq_Hz);
    }
    Write_Amplitude(gManualAmp_mV);
}

/* 解析一帧 (0xFF 结束): 纯数字→幅度 mV; 带 Hz/kHz/MHz→频率 */
static void parseFrame(void)
{
    char buf[RX_BUF_MAX];
    uint8_t n = gRxLen;
    for (uint8_t i = 0; i < n; i++) buf[i] = gRxBuf[i];
    buf[n] = '\0';
    gRxLen = 0;

    /* 前导数值 (支持小数) */
    float val = 0.0f;
    int i = 0;
    bool hasDigit = false;
    while (buf[i] >= '0' && buf[i] <= '9') {
        val = val * 10.0f + (float)(buf[i] - '0');
        i++; hasDigit = true;
    }
    if (buf[i] == '.') {
        i++;
        float f = 0.1f;
        while (buf[i] >= '0' && buf[i] <= '9') {
            val += (float)(buf[i] - '0') * f;
            f *= 0.1f; i++; hasDigit = true;
        }
    }
    if (!hasDigit) return;

    char unit = buf[i];
    if (unit == '\0') {
        /* 纯数字 → 幅度 mV */
        uint32_t amp = (uint32_t)(val + 0.5f);
        if (amp > 650) amp = 650;
        gManualAmp_mV = amp;
    } else {
        /* 带单位 → 频率 (首字母判单位) */
        float hz;
        if (unit == 'M' || unit == 'm')      hz = val * 1000000.0f;  /* MHz */
        else if (unit == 'k' || unit == 'K') hz = val * 1000.0f;     /* kHz */
        else                                 hz = val;               /* Hz  */
        gManualFreq_Hz = (uint32_t)(hz + 0.5f);
    }

    applyManualSource();
}

/* ================================================================
 *  prepDMA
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
    Init_ad9910();

    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_0_INST, ADC12_0_ADCMEM_0));
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID,
        (uint32_t)DL_ADC12_getMemResultAddress(ADC12_1_INST, ADC12_1_ADCMEM_0));

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

    /* 串口屏接收中断 (模块中断已在 SYSCFG init 中启用, 此处仅开 NVIC) */
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);

    VMeasAvg_Init(&gAvgCh0, 3.3f, 12);
    VMeasAvg_Init(&gAvgCh1, 3.3f, 12);
    SlidingAvg_Init(&gSRAvg);
    SlidingAvg_Init(&gPwrAvg);
    SlidingAvg_Init(&gBWAvg);

    /* 上电默认信号源: 1kHz / 50mV */
    applyManualSource();

    for (;;) {
        /* ---- 处理串口屏幅度/频率设定命令 ---- */
        if (gCmdFrame) {
            gCmdFrame = 0;
            parseFrame();
        }

        /* ---- 等待串口屏 'G' 触发一次测量 ---- */
        if (gCmdMeasure) {
            gCmdMeasure = 0;

            /* 重置滑动平均, 从 SR 阶段起步 */
            SlidingAvg_Init(&gSRAvg);
            SlidingAvg_Init(&gPwrAvg);
            SlidingAvg_Init(&gBWAvg);
            gSR_smoothed = 0;
            gPwrSmoothed = 0;
            gBW_smoothed = 0;

            gPhase = PHASE_SLEWRATE;
            Write_Amplitude(450);
            SlewRate_Init();
            SlewRate_prepNextPoint(0);
            prepDMA();
            DL_TimerA_startCounter(TIMER_0_INST);

            /* ---- 一次完整测量周期: SR → 功耗 → UGBW ---- */
            bool cycle_done = false;
            while (!cycle_done) {
        /* =========================================================
         *  1. 等待 DMA 完成
         * ========================================================= */
        while (gADCDone != 0x03) {
            __WFE();
        }
        DL_TimerA_stopCounter(TIMER_0_INST);
        gTick++;

        /* =========================================================
         *  2. 读取频率/采样率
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
            /* STATIC_PWR: DDS=0, 固定采样率 */
            freq_cur = 0;
            load_cur = PWR_SAMPLE_LOAD;
        }

        float fs_cur    = (float)TIMER_CLK_HZ / (float)(load_cur + 1);
        gSampleRate     = (uint32_t)(fs_cur + 0.5f);
        freq = freq_cur;
        load = load_cur;

        /* =========================================================
         *  3. VMeas 双通道
         * ========================================================= */
        VMeasResult_t r0 = VMeas_measure(gADC0Buf, ADC_BUF_SIZE, 3.3f, 12);
        VMeasResult_t r1 = VMeas_measure(gADC1Buf, ADC_BUF_SIZE, 3.3f, 12);

        gVpp0 = r0.vpp;
        gVpp1 = r1.vpp;
        gFreq0_x100 = (uint32_t)((float)freq_cur / 100.0f + 0.5f);
        gFreq1_x100 = gFreq0_x100;

        /* =========================================================
         *  4. 当前阶段处理
         * ========================================================= */
        bool phase_done = false;

        if (gPhase == PHASE_SLEWRATE) {
            /* ---- SR: ADC1, 过零点斜率, 扫全表取 max ---- */
            SlewRateResult_t sr_res;
            phase_done = SlewRate_Process(gADC1Buf, ADC_BUF_SIZE,
                                          &r1, gSampleRate,
                                          &gSR1_x100,
                                          &sr_res);

            /* 只输出最终结果 */
            if (sr_res.is_final) {
                char msg[80];
                sprintf(msg,
                    ">>> SR=%.2fV/us @ f=%luHz <<<\r\n",
                    (double)sr_res.sr_final_x100 / 100.0,
                    (unsigned long)sr_res.sr_max_freq);
                UART_putString(msg);

                /* t6(id=7): 压摆率 V/μs, 2位小数 */
                {
                    char cmd[48], val[16];
                    uint32_t sr_comp = sr_res.sr_final_x100 * 27UL / 10UL;
                    uint32_t sr_i = sr_comp / 100UL;
                    uint32_t sr_f = sr_comp % 100UL;
                    sprintf(val, "%lu.%02lu", (unsigned long)sr_i, (unsigned long)sr_f);
                    sprintf(cmd, "t6.txt=\"%s\"", val);
                    Screen_send(cmd);
                }
            }
        }
        else if (gPhase == PHASE_STATIC_PWR) {
            /* ---- 静态功耗: ADC0 单端测一路 ICC, 总功耗 ×2 ---- */
            gIccP_uA = StaticPwr_LSBtoIcc(r0.vdc, PWR_RSHUNT, PWR_GAIN, 3.3f, 12);
            gPwr_uWp = StaticPwr_computePower(gIccP_uA, PWR_VCCP);
            gPwr_uW  = gPwr_uWp * 2UL;

            /* 8 次滑动平均平滑 */
            gPwrSmoothed = SlidingAvg_Update(&gPwrAvg, gPwr_uW);

            char msg[96];
            sprintf(msg,
                "## PWR: Icc=%luuA P=%luuW (x2=%luuW) avg=%luuW\r\n",
                (unsigned long)gIccP_uA,
                (unsigned long)gPwr_uWp, (unsigned long)gPwr_uW,
                (unsigned long)gPwrSmoothed);
            UART_putString(msg);

            /* t8(id=9): 静态功耗 mW, 1位小数 */
            {
                char cmd[48], val[16];
                uint32_t p_i = gPwrSmoothed / 1000UL;
                uint32_t p_f = (gPwrSmoothed % 1000UL) / 100UL;
                sprintf(val, "%lu.%01lu", (unsigned long)p_i, (unsigned long)p_f);
                sprintf(cmd, "t8.txt=\"%s\"", val);
                Screen_send(cmd);
            }

            phase_done = true;
        }
        else {  /* PHASE_UGBW */
            /* ---- UGBW: ADC1, Vpp 衰减 → -3dB ---- */
            UGBWResult_t ugbw_res;
            phase_done = UGBW_Process(&r1, &ugbw_res);

            /* 只输出最终结果 */
            if (ugbw_res.error) {
                UART_putString("## UGBW_ERR: no signal at ref freq!\r\n");
            } else if (ugbw_res.found) {
                char msg[120];
                sprintf(msg,
                    ">>> -3dB @ %.0f Hz | lo=%luHz(g=%.3f) hi=%luHz(g=%.3f) <<<\r\n",
                    (double)ugbw_res.f_3db,
                    (unsigned long)ugbw_res.freq_lo, (double)ugbw_res.gain_lo,
                    (unsigned long)ugbw_res.freq_hi, (double)ugbw_res.gain_hi);
                UART_putString(msg);

                /* t4(id=5): 带宽 MHz, 2位小数 */
                {
                    char cmd[48], val[16];
                    uint32_t bw_freq = (uint32_t)ugbw_res.f_3db;
                    uint32_t bw_i = bw_freq / 1000000UL;
                    uint32_t bw_f = (bw_freq % 1000000UL) / 10000UL;
                    sprintf(val, "%lu.%02lu", (unsigned long)bw_i, (unsigned long)bw_f);
                    sprintf(cmd, "t4.txt=\"%s\"", val);
                    Screen_send(cmd);
                }
            } else if (ugbw_res.not_reached) {
                UART_putString(">>> -3dB NOT REACHED, restart <<<\r\n");
            }
        }

        /* =========================================================
         *  5. 阶段切换
         * ========================================================= */
        if (phase_done) {
            if (gPhase == PHASE_SLEWRATE) {
                /* SR → 静态功耗: 继电器不动, DDS=0 */
                gPhase = PHASE_STATIC_PWR;
                Write_Amplitude(0);
                DL_TimerA_setLoadValue(TIMER_0_INST, PWR_SAMPLE_LOAD);
                UART_putString(">>> SWITCH: SR → PWR\r\n");
            }
            else if (gPhase == PHASE_STATIC_PWR) {
                /* 静态功耗 → UGBW: 切继电器, DDS=50mV */
                Relay_toggle();
                gPhase = PHASE_UGBW;
                Write_Amplitude(50);
                UGBW_ScanInit();
                UART_putString(">>> SWITCH: PWR → UGBW\r\n");
            }
            else {  /* PHASE_UGBW */
                /* UGBW → SR: 切继电器, DDS=450mV */
                Relay_toggle();
                gPhase = PHASE_SLEWRATE;
                Write_Amplitude(450);
                SlewRate_Init();
                UART_putString(">>> SWITCH: UGBW → SR\r\n");
            }

            /* ---- 三项滑动平均：新阶段=刚完成旧阶段 ---- */
            /* 注: 静态功耗已在前面 avg= 处更新, 此处不重复 */
            if (gPhase == PHASE_STATIC_PWR) {
                /* 刚完成 SR */
                uint32_t sr = SlewRate_getLastMaxSR();
                if (sr > 0) gSR_smoothed = SlidingAvg_Update(&gSRAvg, sr);
            }
            else if (gPhase == PHASE_SLEWRATE) {
                /* 刚完成 UGBW */
                uint32_t bw = UGBW_getLastFreq();
                if (bw > 0) gBW_smoothed = SlidingAvg_Update(&gBWAvg, bw);
                /* UGBW 完成即一个完整测量周期结束 */
                cycle_done = true;
            }

            char line[96];
            uint32_t sr_comp = gSR_smoothed * 27UL / 10UL;  /* ×2.7 补偿 */
            uint32_t srv = sr_comp / 100UL;
            uint32_t src = sr_comp % 100UL;
            uint32_t pwm = gPwrSmoothed / 1000UL;
            sprintf(line,
                "SR=%lu.%02luV/us P=%lumW BW=%luHz\r\n",
                (unsigned long)srv, (unsigned long)src,
                (unsigned long)pwm, (unsigned long)gBW_smoothed);
            UART_putString(line);
        }

        /* =========================================================
         *  6. 准备下一次采集
         * ========================================================= */
        if (gPhase == PHASE_SLEWRATE) {
            SlewRate_prepNextPoint(SlewRate_getCurrIdx());
        } else if (gPhase == PHASE_UGBW) {
            UGBW_prepNextPoint(UGBW_getCurrIdx());
        }
        /* STATIC_PWR: LOAD 已在切换时配置, 无需 prepNextPoint */

        prepDMA();
        DL_TimerA_startCounter(TIMER_0_INST);
        }

        /* ---- 测量完成: 弹起按钮, 恢复手动信号源 ---- */
        Screen_send("bt0.val=0");
        applyManualSource();
        }
        __WFE();
    }
}

/* ================================================================
 *  ADC DMA 中断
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

void UART_0_INST_IRQHandler(void)
{
    if (DL_UART_Main_getPendingInterrupt(UART_0_INST) == DL_UART_MAIN_IIDX_RX) {
        while (!DL_UART_isRXFIFOEmpty(UART_0_INST)) {
            uint8_t b = DL_UART_Main_receiveData(UART_0_INST);
            if (b == 'G' || b == 'g') {
                gCmdMeasure = 1;
                gRxLen = 0;
            } else if (b == 0xFF) {
                if (gRxLen > 0) gCmdFrame = 1;
            } else {
                if (gRxLen < RX_BUF_MAX - 1) {
                    gRxBuf[gRxLen++] = (char)b;
                }
            }
        }
    }
}
