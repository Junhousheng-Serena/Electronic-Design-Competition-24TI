//-----------------------------------------------------------------
// AGC 闭环稳幅: ADC 实测 P1 幅度 -> 调 AD9910 ASF, 把输出 Vpp 钉在目标上
//
// 用法:
//     AGC_init();              // 一次: 配 ADC + 自探测开环增益
//     AGC_SetVpp(300.0f);      // 一次: 初始 —— 按标定直接跳到对应 ASF
//     while (1) AGC_Step();    // 反复: 迭代 —— 闭环微调
//-----------------------------------------------------------------
#ifndef _AGC_H
#define _AGC_H

#include <stdint.h>

// 初始化: 配置 ADC, 并写一个探测 ASF 测出开环增益(计数/ASF), 供初始跳变用。
void  AGC_init(void);

// 【初始】设目标 Vpp(mV), 并按开环增益直接算出 ASF 一步写入(开环, 只跳一次)。
// 换设定值时再调一次即可。
void  AGC_SetVpp(float vpp_mV);

// 【迭代】闭环单步: 测 RMS, 微调 ASF。主循环里反复调用。
void  AGC_Step(void);

// 监控用(可经 UART 打印)
float AGC_GetRms(void);     // 最近一次实测交流 RMS (ADC 计数)
float AGC_GetAsf(void);     // 当前 ASF (0~16383)
float AGC_GetVpp(void);     // 由实测 RMS 估算的当前输出 Vpp (mV)

#endif /* _AGC_H */
