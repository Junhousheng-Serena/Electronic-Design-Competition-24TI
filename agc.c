//-----------------------------------------------------------------
// AGC 闭环稳幅实现 —— 初始(开环按标定跳变) 与 迭代(闭环微调) 分离
//-----------------------------------------------------------------
#include "agc.h"
#include "adc_rms.h"
#include "AD9910.h"

// ===== 反馈标定: 目标RMS(计数) = AGC_CAL_CPV × Vpp(mV) =====
// 由实测点 100 计数 <-> 231 mVpp 得到(含 VDDA、缓冲增益、RC 等实际因素)。
#define AGC_CAL_CPV     (100.0f / 231.0f)   // ≈ 0.433 计数 / mVpp

#define AGC_DAMPING     0.25f               // 迭代每步纠正相对误差的比例
#define AGC_PROBE_ASF   2000.0f             // 启动自标定的探测 ASF(线性区小信号)
#define AGC_ASF_MAX     16383.0f            // 14位上限

static float s_asf    = AGC_PROBE_ASF;      // 当前 ASF
static float s_rms    = 0.0f;               // 最近实测 RMS(计数)
static float s_target = 0.0f;               // 目标 RMS(计数)
static float s_gain   = 0.0f;               // 开环增益: 计数 / ASF-LSB

void AGC_init(void)
{
    ADC_RMS_init();

    // 自标定: 写探测 ASF -> 测 RMS -> 得开环增益(幅度对 ASF 线性, 用于初始跳变)
    s_asf = AGC_PROBE_ASF;
    Write_ASF((uint16_t)s_asf);
    s_rms  = ADC_RMS_measure();
    s_gain = (s_rms > 1.0f) ? (s_rms / AGC_PROBE_ASF) : 0.0f;
}

// 初始: 按标定一步算出 ASF 写入(开环)
void AGC_SetVpp(float vpp_mV)
{
    s_target = AGC_CAL_CPV * vpp_mV;        // 目标交流 RMS(计数)

    if (s_gain > 0.0f) {
        s_asf = s_target / s_gain;          // 由开环增益直接得初始 ASF
        if (s_asf < 1.0f)        s_asf = 1.0f;
        if (s_asf > AGC_ASF_MAX) s_asf = AGC_ASF_MAX;
        Write_ASF((uint16_t)s_asf);
    }
}

// 迭代: 闭环单步微调
void AGC_Step(void)
{
    if (s_target <= 0.0f) return;           // 还没设目标就不动

    s_rms = ADC_RMS_measure();
    if (s_rms > 1.0f) {
        // 归一化积分: 用相对误差自适应步长
        s_asf *= 1.0f + AGC_DAMPING * (s_target - s_rms) / s_rms;
        if (s_asf < 1.0f)        s_asf = 1.0f;
        if (s_asf > AGC_ASF_MAX) s_asf = AGC_ASF_MAX;
    }
    Write_ASF((uint16_t)s_asf);
}

float AGC_GetRms(void) { return s_rms; }
float AGC_GetAsf(void) { return s_asf; }
float AGC_GetVpp(void) { return s_rms / AGC_CAL_CPV; }   // 估算当前 Vpp(mV)
