################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/app_diag.c \
../Core/Src/dev_relay8_di8_modbus.c \
../Core/Src/ds18b20_rs485.c \
../Core/Src/main.c \
../Core/Src/modbus_rtu.c \
../Core/Src/modules.c \
../Core/Src/modules_stub.c \
../Core/Src/netcmd.c \
../Core/Src/stm32h7xx_hal_msp.c \
../Core/Src/stm32h7xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c 

OBJS += \
./Core/Src/app_diag.o \
./Core/Src/dev_relay8_di8_modbus.o \
./Core/Src/ds18b20_rs485.o \
./Core/Src/main.o \
./Core/Src/modbus_rtu.o \
./Core/Src/modules.o \
./Core/Src/modules_stub.o \
./Core/Src/netcmd.o \
./Core/Src/stm32h7xx_hal_msp.o \
./Core/Src/stm32h7xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o 

C_DEPS += \
./Core/Src/app_diag.d \
./Core/Src/dev_relay8_di8_modbus.d \
./Core/Src/ds18b20_rs485.d \
./Core/Src/main.d \
./Core/Src/modbus_rtu.d \
./Core/Src/modules.d \
./Core/Src/modules_stub.d \
./Core/Src/netcmd.d \
./Core/Src/stm32h7xx_hal_msp.d \
./Core/Src/stm32h7xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DHSE_VALUE=8000000U -DCORE_CM7 -DUSE_HAL_DRIVER -DSTM32H755xx -DUSE_PWR_DIRECT_SMPS_SUPPLY -DUSE_NUCLEO_64 -c -I../Core/Inc -I../../Drivers/STM32H7xx_HAL_Driver/Inc -I../../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../../Drivers/BSP/STM32H7xx_Nucleo -I../../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../../Drivers/CMSIS/Include -I../LWIP/App -I../LWIP/Target -I../../Middlewares/Third_Party/LwIP/src/include -I../../Middlewares/Third_Party/LwIP/system -I../../Drivers/BSP/Components/lan8742 -I../../Middlewares/Third_Party/LwIP/src/include/netif/ppp -I../../Middlewares/Third_Party/LwIP/src/include/lwip -I../../Middlewares/Third_Party/LwIP/src/include/lwip/apps -I../../Middlewares/Third_Party/LwIP/src/include/lwip/priv -I../../Middlewares/Third_Party/LwIP/src/include/lwip/prot -I../../Middlewares/Third_Party/LwIP/src/include/netif -I../../Middlewares/Third_Party/LwIP/src/include/compat/posix -I../../Middlewares/Third_Party/LwIP/src/include/compat/posix/arpa -I../../Middlewares/Third_Party/LwIP/src/include/compat/posix/net -I../../Middlewares/Third_Party/LwIP/src/include/compat/posix/sys -I../../Middlewares/Third_Party/LwIP/src/include/compat/stdc -I../../Middlewares/Third_Party/LwIP/system/arch -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/app_diag.cyclo ./Core/Src/app_diag.d ./Core/Src/app_diag.o ./Core/Src/app_diag.su ./Core/Src/dev_relay8_di8_modbus.cyclo ./Core/Src/dev_relay8_di8_modbus.d ./Core/Src/dev_relay8_di8_modbus.o ./Core/Src/dev_relay8_di8_modbus.su ./Core/Src/ds18b20_rs485.cyclo ./Core/Src/ds18b20_rs485.d ./Core/Src/ds18b20_rs485.o ./Core/Src/ds18b20_rs485.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/modbus_rtu.cyclo ./Core/Src/modbus_rtu.d ./Core/Src/modbus_rtu.o ./Core/Src/modbus_rtu.su ./Core/Src/modules.cyclo ./Core/Src/modules.d ./Core/Src/modules.o ./Core/Src/modules.su ./Core/Src/modules_stub.cyclo ./Core/Src/modules_stub.d ./Core/Src/modules_stub.o ./Core/Src/modules_stub.su ./Core/Src/netcmd.cyclo ./Core/Src/netcmd.d ./Core/Src/netcmd.o ./Core/Src/netcmd.su ./Core/Src/stm32h7xx_hal_msp.cyclo ./Core/Src/stm32h7xx_hal_msp.d ./Core/Src/stm32h7xx_hal_msp.o ./Core/Src/stm32h7xx_hal_msp.su ./Core/Src/stm32h7xx_it.cyclo ./Core/Src/stm32h7xx_it.d ./Core/Src/stm32h7xx_it.o ./Core/Src/stm32h7xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su

.PHONY: clean-Core-2f-Src

