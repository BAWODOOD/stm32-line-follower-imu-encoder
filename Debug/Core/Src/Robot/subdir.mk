################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/Robot/robot.c 

OBJS += \
./Core/Src/Robot/robot.o 

C_DEPS += \
./Core/Src/Robot/robot.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/Robot/%.o Core/Src/Robot/%.su Core/Src/Robot/%.cyclo: ../Core/Src/Robot/%.c Core/Src/Robot/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB -c -I../Core/Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F1xx/Include -I../Drivers/CMSIS/Include -I"C:/Users/Sl7lS/Desktop/LineFollowerRobot/Core/Src/Robot" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -ftls-model=local-exec -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Core-2f-Src-2f-Robot

clean-Core-2f-Src-2f-Robot:
	-$(RM) ./Core/Src/Robot/robot.cyclo ./Core/Src/Robot/robot.d ./Core/Src/Robot/robot.o ./Core/Src/Robot/robot.su

.PHONY: clean-Core-2f-Src-2f-Robot

