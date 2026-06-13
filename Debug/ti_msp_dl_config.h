/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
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
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)



#define CPUCLK_FREQ                                                     32000000



/* Defines for TIMER_0 */
#define TIMER_0_INST                                                     (TIMA0)
#define TIMER_0_INST_IRQHandler                                 TIMA0_IRQHandler
#define TIMER_0_INST_INT_IRQN                                   (TIMA0_INT_IRQn)
#define TIMER_0_INST_LOAD_VALUE                                           (110U)
#define TIMER_0_INST_PUB_0_CH                                                (1)
#define TIMER_0_INST_PUB_1_CH                                                (2)



/* Defines for UART_0 */
#define UART_0_INST                                                        UART1
#define UART_0_INST_FREQUENCY                                           32000000
#define UART_0_INST_IRQHandler                                  UART1_IRQHandler
#define UART_0_INST_INT_IRQN                                      UART1_INT_IRQn
#define GPIO_UART_0_RX_PORT                                                GPIOA
#define GPIO_UART_0_TX_PORT                                                GPIOA
#define GPIO_UART_0_RX_PIN                                         DL_GPIO_PIN_9
#define GPIO_UART_0_TX_PIN                                         DL_GPIO_PIN_8
#define GPIO_UART_0_IOMUX_RX                                     (IOMUX_PINCM20)
#define GPIO_UART_0_IOMUX_TX                                     (IOMUX_PINCM19)
#define GPIO_UART_0_IOMUX_RX_FUNC                      IOMUX_PINCM20_PF_UART1_RX
#define GPIO_UART_0_IOMUX_TX_FUNC                      IOMUX_PINCM19_PF_UART1_TX
#define UART_0_BAUD_RATE                                                  (9600)
#define UART_0_IBRD_32_MHZ_9600_BAUD                                       (208)
#define UART_0_FBRD_32_MHZ_9600_BAUD                                        (21)





/* Defines for ADC12_0 */
#define ADC12_0_INST                                                        ADC0
#define ADC12_0_INST_IRQHandler                                  ADC0_IRQHandler
#define ADC12_0_INST_INT_IRQN                                    (ADC0_INT_IRQn)
#define ADC12_0_ADCMEM_0                                      DL_ADC12_MEM_IDX_0
#define ADC12_0_ADCMEM_0_REF                     DL_ADC12_REFERENCE_VOLTAGE_VDDA
#define ADC12_0_ADCMEM_0_REF_VOLTAGE_V                                       3.3
#define ADC12_0_INST_SUB_CH                                                  (1)
#define GPIO_ADC12_0_C2_PORT                                               GPIOA
#define GPIO_ADC12_0_C2_PIN                                       DL_GPIO_PIN_25
#define GPIO_ADC12_0_IOMUX_C2                                    (IOMUX_PINCM55)
#define GPIO_ADC12_0_IOMUX_C2_FUNC                (IOMUX_PINCM55_PF_UNCONNECTED)

/* Defines for ADC12_1 */
#define ADC12_1_INST                                                        ADC1
#define ADC12_1_INST_IRQHandler                                  ADC1_IRQHandler
#define ADC12_1_INST_INT_IRQN                                    (ADC1_INT_IRQn)
#define ADC12_1_ADCMEM_0                                      DL_ADC12_MEM_IDX_0
#define ADC12_1_ADCMEM_0_REF                     DL_ADC12_REFERENCE_VOLTAGE_VDDA
#define ADC12_1_ADCMEM_0_REF_VOLTAGE_V                                       3.3
#define ADC12_1_INST_SUB_CH                                                  (2)
#define GPIO_ADC12_1_C2_PORT                                               GPIOA
#define GPIO_ADC12_1_C2_PIN                                       DL_GPIO_PIN_17
#define GPIO_ADC12_1_IOMUX_C2                                    (IOMUX_PINCM39)
#define GPIO_ADC12_1_IOMUX_C2_FUNC                (IOMUX_PINCM39_PF_UNCONNECTED)



/* Defines for DMA_CH0 */
#define DMA_CH0_CHAN_ID                                                      (1)
#define ADC12_0_INST_DMA_TRIGGER                      (DMA_ADC0_EVT_GEN_BD_TRIG)
/* Defines for DMA_CH1 */
#define DMA_CH1_CHAN_ID                                                      (0)
#define ADC12_1_INST_DMA_TRIGGER                      (DMA_ADC1_EVT_GEN_BD_TRIG)


/* Port definition for Pin Group GPIO_LEDS */
#define GPIO_LEDS_PORT                                                   (GPIOA)

/* Defines for USER_LED_1: GPIOA.0 with pinCMx 1 on package pin 33 */
#define GPIO_LEDS_USER_LED_1_PIN                                 (DL_GPIO_PIN_0)
#define GPIO_LEDS_USER_LED_1_IOMUX                                (IOMUX_PINCM1)
/* Port definition for Pin Group swtich0 */
#define swtich0_PORT                                                     (GPIOA)

/* Defines for PIN_15: GPIOA.15 with pinCMx 37 on package pin 8 */
#define swtich0_PIN_15_PIN                                      (DL_GPIO_PIN_15)
#define swtich0_PIN_15_IOMUX                                     (IOMUX_PINCM37)
/* Port definition for Pin Group AD9910A */
#define AD9910A_PORT                                                     (GPIOA)

/* Defines for PF0: GPIOA.12 with pinCMx 34 on package pin 5 */
#define AD9910A_PF0_PIN                                         (DL_GPIO_PIN_12)
#define AD9910A_PF0_IOMUX                                        (IOMUX_PINCM34)
/* Defines for PF1: GPIOA.13 with pinCMx 35 on package pin 6 */
#define AD9910A_PF1_PIN                                         (DL_GPIO_PIN_13)
#define AD9910A_PF1_IOMUX                                        (IOMUX_PINCM35)
/* Defines for DRC: GPIOA.14 with pinCMx 36 on package pin 7 */
#define AD9910A_DRC_PIN                                         (DL_GPIO_PIN_14)
#define AD9910A_DRC_IOMUX                                        (IOMUX_PINCM36)
/* Defines for DRH: GPIOA.18 with pinCMx 40 on package pin 11 */
#define AD9910A_DRH_PIN                                         (DL_GPIO_PIN_18)
#define AD9910A_DRH_IOMUX                                        (IOMUX_PINCM40)
/* Port definition for Pin Group AD9910B */
#define AD9910B_PORT                                                     (GPIOB)

/* Defines for SCK: GPIOB.6 with pinCMx 23 on package pin 58 */
#define AD9910B_SCK_PIN                                          (DL_GPIO_PIN_6)
#define AD9910B_SCK_IOMUX                                        (IOMUX_PINCM23)
/* Defines for SDI: GPIOB.12 with pinCMx 29 on package pin 64 */
#define AD9910B_SDI_PIN                                         (DL_GPIO_PIN_12)
#define AD9910B_SDI_IOMUX                                        (IOMUX_PINCM29)
/* Defines for CSN: GPIOB.13 with pinCMx 30 on package pin 1 */
#define AD9910B_CSN_PIN                                         (DL_GPIO_PIN_13)
#define AD9910B_CSN_IOMUX                                        (IOMUX_PINCM30)
/* Defines for IUP: GPIOB.15 with pinCMx 32 on package pin 3 */
#define AD9910B_IUP_PIN                                         (DL_GPIO_PIN_15)
#define AD9910B_IUP_IOMUX                                        (IOMUX_PINCM32)
/* Defines for MRT: GPIOB.17 with pinCMx 43 on package pin 14 */
#define AD9910B_MRT_PIN                                         (DL_GPIO_PIN_17)
#define AD9910B_MRT_IOMUX                                        (IOMUX_PINCM43)
/* Defines for PF2: GPIOB.20 with pinCMx 48 on package pin 19 */
#define AD9910B_PF2_PIN                                         (DL_GPIO_PIN_20)
#define AD9910B_PF2_IOMUX                                        (IOMUX_PINCM48)
/* Port definition for Pin Group switch1 */
#define switch1_PORT                                                     (GPIOB)

/* Defines for PIN_3: GPIOB.3 with pinCMx 16 on package pin 51 */
#define switch1_PIN_3_PIN                                        (DL_GPIO_PIN_3)
#define switch1_PIN_3_IOMUX                                      (IOMUX_PINCM16)
/* Defines for PIN_2: GPIOB.2 with pinCMx 15 on package pin 50 */
#define switch1_PIN_2_PIN                                        (DL_GPIO_PIN_2)
#define switch1_PIN_2_IOMUX                                      (IOMUX_PINCM15)


/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_TIMER_0_init(void);
void SYSCFG_DL_UART_0_init(void);
void SYSCFG_DL_ADC12_0_init(void);
void SYSCFG_DL_ADC12_1_init(void);
void SYSCFG_DL_DMA_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
