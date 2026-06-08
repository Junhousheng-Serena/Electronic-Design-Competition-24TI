//-----------------------------------------------------------------
// AD9910 DDS 驱动 (软件模拟串行口 bit-bang)
// 原作者: 凌智电子 (STM32 版)
// 移植  : 移植到 TI MSPM0G3507 (LP-MSPM0G3507) + MSPM0 SDK DriverLib
//
// 说明: 时序逻辑与原 STM32 驱动完全一致, 仅把 GPIO 读写宏与延时换成
//       MSPM0 DriverLib 接口。引脚分配见 ti_msp_dl_config.h / ad9910_dds.syscfg。
//-----------------------------------------------------------------
#ifndef _AD9910_H
#define _AD9910_H

#include <stdint.h>
#include "ti_msp_dl_config.h"

//---------------- GPIO 控制宏 (xxx_Set = 输出高, xxx_Clr = 输出低) -------------
// 串行配置接口
#define AD9910_SCK_Set   DL_GPIO_setPins(AD9910B_PORT,   AD9910B_SCK_PIN)   // SCK
#define AD9910_SCK_Clr   DL_GPIO_clearPins(AD9910B_PORT, AD9910B_SCK_PIN)

#define AD9910_SDI_Set   DL_GPIO_setPins(AD9910B_PORT,   AD9910B_SDI_PIN)   // SDIO
#define AD9910_SDI_Clr   DL_GPIO_clearPins(AD9910B_PORT, AD9910B_SDI_PIN)

#define AD9910_CSN_Set   DL_GPIO_setPins(AD9910B_PORT,   AD9910B_CSN_PIN)   // CSB 片选
#define AD9910_CSN_Clr   DL_GPIO_clearPins(AD9910B_PORT, AD9910B_CSN_PIN)

#define AD9910_IUP_Set   DL_GPIO_setPins(AD9910B_PORT,   AD9910B_IUP_PIN)   // I/O_UPDATE
#define AD9910_IUP_Clr   DL_GPIO_clearPins(AD9910B_PORT, AD9910B_IUP_PIN)

#define AD9910_MRT_Set   DL_GPIO_setPins(AD9910B_PORT,   AD9910B_MRT_PIN)   // MASTER_RESET
#define AD9910_MRT_Clr   DL_GPIO_clearPins(AD9910B_PORT, AD9910B_MRT_PIN)

// Profile 选择
#define AD9910_PF0_Set   DL_GPIO_setPins(AD9910A_PORT,   AD9910A_PF0_PIN)
#define AD9910_PF0_Clr   DL_GPIO_clearPins(AD9910A_PORT, AD9910A_PF0_PIN)

#define AD9910_PF1_Set   DL_GPIO_setPins(AD9910A_PORT,   AD9910A_PF1_PIN)
#define AD9910_PF1_Clr   DL_GPIO_clearPins(AD9910A_PORT, AD9910A_PF1_PIN)

#define AD9910_PF2_Set   DL_GPIO_setPins(AD9910B_PORT,   AD9910B_PF2_PIN)
#define AD9910_PF2_Clr   DL_GPIO_clearPins(AD9910B_PORT, AD9910B_PF2_PIN)

// 数字斜坡 (扫频时用)
#define AD9910_DRC_Set   DL_GPIO_setPins(AD9910A_PORT,   AD9910A_DRC_PIN)   // DRCTL
#define AD9910_DRC_Clr   DL_GPIO_clearPins(AD9910A_PORT, AD9910A_DRC_PIN)

#define AD9910_DRH_Set   DL_GPIO_setPins(AD9910A_PORT,   AD9910A_DRH_PIN)   // DRHOLD
#define AD9910_DRH_Clr   DL_GPIO_clearPins(AD9910A_PORT, AD9910A_DRH_PIN)

//------------------------------ 延时 ----------------------------------------
// 32MHz SYSOSC: 1ms ≈ 32000 cycles
#define AD9910_Delay_ms(ms)   delay_cycles((uint32_t)(ms) * (CPUCLK_FREQ / 1000U))

void Delay_ns(int t);

void Init_ad9910(void);
void Freq_convert(float Freq);                                  // 写频率 (Hz)

void txd_8bit(unsigned char txdat);
void Txcfr(void);

void Write_Amplitude(unsigned int Amp);                         // 写幅度, 范围: 1~650 mV
void Write_ASF(uint16_t asf);                                   // 直接写 14位幅度字(闭环用)
void Write_Phase(unsigned int Degree);                          // 写相位, 单位: 度

// 线性扫频(硬件 DRG): 下限频率, 上限频率, 频率步进(Hz), 步进时间间隔(ns, 范围 4*(1~65536)ns)
void SweepFre(unsigned long int SweepMinFre, unsigned long int SweepMaxFre,
              unsigned long int SweepStepFre, unsigned long int SweepTime);

// 对数扫频(软件步进): 起始频率(Hz), 终止频率(Hz), 频点数(>=2), 每点停留(微秒)
void LogSweep(float fStart, float fStop, unsigned int points, unsigned int dwell_us);

void Square_wave(unsigned int Sample_interval);                 // 方波, 采样间隔 4*(1~65536)ns

typedef enum {
    TRIG_WAVE = 0,
    SQUARE_WAVE,
    SINC_WAVE,
} AD9910_WAVE_ENUM;

void AD9910_RAM_WAVE_Set(AD9910_WAVE_ENUM wave, float Freq);

void Square_wave1(unsigned int Sample_interval);
void Sawtooth_wave1(unsigned int Sample_interval);
void Txramdata1(int wave_num);

#endif /* _AD9910_H */
