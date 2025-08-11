################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (11.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/lcd/lcd.c 

OBJS += \
./Core/lcd/lcd.o 

C_DEPS += \
./Core/lcd/lcd.d 


# Each subdirectory must supply rules for building sources it contributes
Core/lcd/%.o Core/lcd/%.su Core/lcd/%.cyclo: ../Core/lcd/%.c Core/lcd/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m0 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F072xB -c -I../Core/Inc -I"C:/Users/Justus RajaSekaran/Downloads/Electronics/Embedded/Regenerative/Regenerative Braking-20240326T084134Z-001/Regenerative Braking/project/Core/lcd" -I../Drivers/STM32F0xx_HAL_Driver/Inc -I../Drivers/STM32F0xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F0xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Core-2f-lcd

clean-Core-2f-lcd:
	-$(RM) ./Core/lcd/lcd.cyclo ./Core/lcd/lcd.d ./Core/lcd/lcd.o ./Core/lcd/lcd.su

.PHONY: clean-Core-2f-lcd

