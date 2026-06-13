/*
 * ugbw.c — 单位增益带宽测量模块
 *
 * 频率表 + 定时器控制 + 混叠计算 + 扫频状态机
 *
 * 扫频策略:
 *   低频自参考 → 逐点扫频 → -3dB 内插截止频率
 *   采样: fs = f × 25/26 (欠采样)
 *   判据: Vpp 衰减到参考的 0.707 倍以下
 */

#include "ugbw.h"
#include "AD9910.h"
#include "ti_msp_dl_config.h"
#include <math.h>

#define UGBW_TIMER_CLK_HZ  32000000UL

/* ================================================================
 *  扫频频率表 (纯频率, LOAD 由 UGBW_ComputeLoad() 动态计算)
 *
 *  fs = f × 25/26 ≈ 0.962f, 量化取整, 保证 fs < f 欠采样
 * ================================================================ */
const uint32_t gUGBW_FreqTable[UGBW_N_POINTS] = {
    300000,   /*  0 */
    324676,   /*  1 */
    351383,   /*  2 */
    380286,   /*  3 */
    411566,   /*  4 */
    445419,   /*  5 */
    482057,   /*  6 */
    521709,   /*  7 */
    564622,   /*  8 */
    611064,   /*  9 */
    661327,   /* 10 */
    715725,   /* 11 */
    774597,   /* 12 */
    838311,   /* 13 */
    907266,   /* 14 */
    981893,   /* 15 */
    1062659,  /* 16 */
    1150067,  /* 17 */
    1244666,  /* 18 */
    1347046,  /* 19 */
    1457847,  /* 20 */
    1577762,  /* 21 */
    1707540,  /* 22 */
    1847994,  /* 23 */
    1920000,  /* 24 */
};

/* ---- UGBW 扫频状态 (模块内部) ---- */
typedef enum {
    UGBW_PHASE_REF,       /* 最低频点取 Vpp 参考 */
    UGBW_PHASE_SWEEP      /* 逐点扫频, 检测 -3dB */
} UGBW_ScanPhase_t;

static UGBW_ScanPhase_t gUGBW_Phase    = UGBW_PHASE_REF;
static int              gUGBW_Idx       = 0;
static float            gUGBW_VppRef    = 0.0f;
static float            gUGBW_PrevGain  = 1.0f;
static uint32_t         gUGBW_PrevFreq  = 0;
static uint32_t         gUGBW_CurrLoad  = 0;
static uint32_t         gUGBWLastFreq   = 0;    /* 上轮 -3dB 频率 */

/* ================================================================
 *  定时器控制 (底层)
 *
 *  initTimerMode 之后必须重配 event/publisher, 否则 ADC 丢失触发
 * ================================================================ */
static void reconfigureTimerEvents(void)
{
    DL_TimerA_enableEvent(TIMER_0_INST,
        DL_TIMERA_EVENT_ROUTE_1, DL_TIMERA_EVENT_ZERO_EVENT);
    DL_TimerA_setPublisherChanID(TIMER_0_INST,
        DL_TIMERA_PUBLISHER_INDEX_0, TIMER_0_INST_PUB_0_CH);

    DL_TimerA_enableEvent(TIMER_0_INST,
        DL_TIMERA_EVENT_ROUTE_2, DL_TIMERA_EVENT_ZERO_EVENT);
    DL_TimerA_setPublisherChanID(TIMER_0_INST,
        DL_TIMERA_PUBLISHER_INDEX_1, TIMER_0_INST_PUB_1_CH);
}

void UGBW_SetTimerPeriod(uint32_t period)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = period;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_STOP;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);

    reconfigureTimerEvents();
}

void UGBW_RestoreSampleRate(void)
{
    DL_TimerA_stopCounter(TIMER_0_INST);

    DL_TimerA_TimerConfig cfg = {0};
    cfg.period     = 3U;
    cfg.timerMode  = DL_TIMER_TIMER_MODE_PERIODIC;
    cfg.startTimer = DL_TIMER_STOP;
    DL_TimerA_initTimerMode(TIMER_0_INST, &cfg);

    reconfigureTimerEvents();
}

/* ================================================================
 *  UGBW_ComputeLoad: 按 fs = f × 25/26 计算 Timer LOAD 值
 *
 *  LOAD+1 = TIMER_CLK / fs = TIMER_CLK × 26 / (25 × f)
 * ================================================================ */
uint32_t UGBW_ComputeLoad(uint32_t freq)
{
    uint32_t num, den, load;

    num = UGBW_TIMER_CLK_HZ * 26UL;
    den = 25UL * freq;
    load = (num + den / 2UL) / den;

    if (load < 2UL) {
        load = 2UL;
    }
    load -= 1UL;

    /* 保证严格欠采样: fs < freq */
    if (UGBW_TIMER_CLK_HZ / (load + 1UL) >= freq) {
        load++;
    }

    return load;
}

/* ================================================================
 *  混叠计算 (诊断用)
 * ================================================================ */
float UGBW_ComputeAlias(float f_sig, uint32_t load)
{
    float fs = (float)UGBW_TIMER_CLK_HZ / (float)(load + 1);
    int   k  = (int)roundf(f_sig / fs);
    return fabsf(f_sig - (float)k * fs);
}

/* ================================================================
 *  UGBW 扫频 API
 * ================================================================ */

void UGBW_ScanInit(void)
{
    gUGBW_Phase    = UGBW_PHASE_REF;
    gUGBW_Idx       = 0;
    gUGBW_VppRef    = 0.0f;
    gUGBW_PrevGain  = 1.0f;
    gUGBW_PrevFreq  = 0;
    gUGBW_CurrLoad  = 0;
}

void UGBW_prepNextPoint(int idx)
{
    uint32_t target_freq = gUGBW_FreqTable[idx];

    /* 计算定时器 LOAD (fs = f * 25/26) */
    gUGBW_CurrLoad = UGBW_ComputeLoad(target_freq);

    /* 反推 DDS 频率 = 完美采样频率 × 26/25 */
    float actual_fs   = (float)UGBW_TIMER_CLK_HZ / (float)(gUGBW_CurrLoad + 1);
    float perfect_freq = actual_fs * 26.0f / 25.0f;

    Freq_convert(perfect_freq);
    AD9910_Delay_ms(1);

    DL_TimerA_setLoadValue(TIMER_0_INST, gUGBW_CurrLoad);
    AD9910_Delay_ms(1);
}

int UGBW_getCurrIdx(void)
{
    return gUGBW_Idx;
}

uint32_t UGBW_getCurrFreq(void)
{
    return gUGBW_FreqTable[gUGBW_Idx];
}

uint32_t UGBW_getLoad(void)
{
    return gUGBW_CurrLoad;
}

uint32_t UGBW_getLastFreq(void)
{
    return gUGBWLastFreq;
}

/*
 * UGBW_Process: -3dB 扫频状态机（纯计算，不产出文本）
 *
 * 返回 true  → -3dB 已找到
 * 返回 false → 扫频继续
 */
bool UGBW_Process(const VMeasResult_t *r1, UGBWResult_t *result)
{
    uint32_t freq_cur = gUGBW_FreqTable[gUGBW_Idx];
    float fs_cur = (float)UGBW_TIMER_CLK_HZ / (float)(gUGBW_CurrLoad + 1);
    float fa_cur = UGBW_ComputeAlias((float)freq_cur, gUGBW_CurrLoad);

    /* 公共字段 */
    if (result) {
        result->found       = false;
        result->is_ref      = (gUGBW_Phase == UGBW_PHASE_REF);
        result->error       = false;
        result->not_reached = false;
        result->sweep_idx   = gUGBW_Idx;
        result->freq_hz     = freq_cur;
        result->vpp_lsb     = r1->vpp;
        result->fs_khz      = fs_cur / 1000.0f;
        result->fa_khz      = fa_cur / 1000.0f;
        result->load        = gUGBW_CurrLoad;
        result->f_3db       = 0.0f;
        result->gain_lo     = 0.0f;
        result->gain_hi     = 0.0f;
        result->freq_lo     = 0;
        result->freq_hi     = 0;
    }

    if (gUGBW_Phase == UGBW_PHASE_REF) {
        /* ---- 第0点: 记录 Vpp 参考 ---- */
        if (r1->vpp > 0) {
            gUGBW_VppRef   = (float)r1->vpp;
            gUGBW_PrevGain = 1.0f;
            gUGBW_PrevFreq = freq_cur;
            gUGBW_Phase    = UGBW_PHASE_SWEEP;
            gUGBW_Idx      = 1;

            if (result) {
                result->is_ref   = true;
                result->vpp_ref  = gUGBW_VppRef;
                result->gain_norm = 1.0f;
            }
        } else {
            if (result) {
                result->error = true;
            }
        }
        return false;
    }

    /* UGBW_PHASE_SWEEP */
    float gain_norm;
    if (r1->vpp > 0 && gUGBW_VppRef > 1.0f) {
        gain_norm = (float)r1->vpp / gUGBW_VppRef;
    } else {
        gain_norm = gUGBW_PrevGain;
    }

    if (result) {
        result->vpp_ref   = gUGBW_VppRef;
        result->gain_norm = gain_norm;
    }

    /* 检测 -3dB 穿越: 增益从 >=0.707 跌到 <0.707 */
    if (gain_norm < 0.707f && gUGBW_PrevGain >= 0.707f && gUGBW_Idx > 0) {
        float f_ugbw;
        if (gain_norm < gUGBW_PrevGain) {
            float t = (0.707f - gUGBW_PrevGain) / (gain_norm - gUGBW_PrevGain);
            f_ugbw = (float)gUGBW_PrevFreq
                   + t * (float)(freq_cur - gUGBW_PrevFreq);
        } else {
            f_ugbw = (float)gUGBW_PrevFreq;
        }

        if (result) {
            result->found    = true;
            result->f_3db    = f_ugbw;
            result->gain_lo  = gUGBW_PrevGain;  /* 低频, >0.707 */
            result->gain_hi  = gain_norm;        /* 高频, <0.707 */
            result->freq_lo  = gUGBW_PrevFreq;
            result->freq_hi  = freq_cur;
        }

        /* 保存结果, 重新开始扫频 */
        gUGBWLastFreq = (uint32_t)f_ugbw;
        gUGBW_Phase   = UGBW_PHASE_REF;
        gUGBW_Idx     = 0;
        return true;
    }

    gUGBW_PrevGain = gain_norm;
    gUGBW_PrevFreq = freq_cur;
    gUGBW_Idx++;

    if (gUGBW_Idx >= UGBW_N_POINTS) {
        if (result) {
            result->not_reached = true;
        }
        gUGBWLastFreq = 0;
        gUGBW_Phase   = UGBW_PHASE_REF;
        gUGBW_Idx     = 0;
        /* 注意: 此时返回 false, 因为没找到 -3dB */
    }

    return false;
}
