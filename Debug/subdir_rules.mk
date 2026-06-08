################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
%.o: ../%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Arm Compiler - building file: "$<"'
	"D:/M0/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O2 -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang" -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang/Debug" -I"D:/M0/mspm0_sdk_2_10_00_04/source/third_party/CMSIS/Core/Include" -I"D:/M0/mspm0_sdk_2_10_00_04/source" -gdwarf-3 -Wall -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

adc12_simultaneous_trigger_event.o: ../adc12_simultaneous_trigger_event.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Arm Compiler - building file: "$<"'
	"D:/M0/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O0 -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang" -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang/Debug" -I"D:/M0/mspm0_sdk_2_10_00_04/source/third_party/CMSIS/Core/Include" -I"D:/M0/mspm0_sdk_2_10_00_04/source" -gdwarf-3 -Wall -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(basename\ $(<F)).o"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

build-2090738668: ../adc12_simultaneous_trigger_event.syscfg
	@echo 'SysConfig - building file: "$<"'
	"D:/M0/CCS/ccs/utils/sysconfig_1.27.1/sysconfig_cli.bat" -s "D:/M0/mspm0_sdk_2_10_00_04/.metadata/product.json" --script "C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang/adc12_simultaneous_trigger_event.syscfg" -o "." --compiler ticlang
	@echo 'Finished building: "$<"'
	@echo ' '

device_linker.cmd: build-2090738668 ../adc12_simultaneous_trigger_event.syscfg
device.opt: build-2090738668
device.cmd.genlibs: build-2090738668
ti_msp_dl_config.c: build-2090738668
ti_msp_dl_config.h: build-2090738668
Event.dot: build-2090738668

%.o: ./%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Arm Compiler - building file: "$<"'
	"D:/M0/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O2 -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang" -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang/Debug" -I"D:/M0/mspm0_sdk_2_10_00_04/source/third_party/CMSIS/Core/Include" -I"D:/M0/mspm0_sdk_2_10_00_04/source" -gdwarf-3 -Wall -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

startup_mspm0g350x_ticlang.o: D:/M0/mspm0_sdk_2_10_00_04/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Arm Compiler - building file: "$<"'
	"D:/M0/CCS/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe" -c @"device.opt"  -march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb -O2 -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang" -I"C:/Users/liu/workspace_ccstheia/adc12_simultaneous_trigger_event_LP_MSPM0G3507_nortos_ticlang/Debug" -I"D:/M0/mspm0_sdk_2_10_00_04/source/third_party/CMSIS/Core/Include" -I"D:/M0/mspm0_sdk_2_10_00_04/source" -gdwarf-3 -Wall -MMD -MP -MF"$(basename $(<F)).d_raw" -MT"$(@)"  $(GEN_OPTS__FLAG) -o"$@" "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


