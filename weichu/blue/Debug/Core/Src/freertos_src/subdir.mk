################################################################################
# Automatically-generated style fragment for FreeRTOS sources.
################################################################################

C_SRCS += \
../Core/Src/freertos_src/event_groups.c \
../Core/Src/freertos_src/heap_4.c \
../Core/Src/freertos_src/list.c \
../Core/Src/freertos_src/port.c \
../Core/Src/freertos_src/queue.c \
../Core/Src/freertos_src/stream_buffer.c \
../Core/Src/freertos_src/tasks.c \
../Core/Src/freertos_src/timers.c

OBJS += \
./Core/Src/freertos_src/event_groups.o \
./Core/Src/freertos_src/heap_4.o \
./Core/Src/freertos_src/list.o \
./Core/Src/freertos_src/port.o \
./Core/Src/freertos_src/queue.o \
./Core/Src/freertos_src/stream_buffer.o \
./Core/Src/freertos_src/tasks.o \
./Core/Src/freertos_src/timers.o

C_DEPS += \
./Core/Src/freertos_src/event_groups.d \
./Core/Src/freertos_src/heap_4.d \
./Core/Src/freertos_src/list.d \
./Core/Src/freertos_src/port.d \
./Core/Src/freertos_src/queue.d \
./Core/Src/freertos_src/stream_buffer.d \
./Core/Src/freertos_src/tasks.d \
./Core/Src/freertos_src/timers.d

Core/Src/freertos_src/%.o Core/Src/freertos_src/%.su Core/Src/freertos_src/%.cyclo: ../Core/Src/freertos_src/%.c Core/Src/freertos_src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F446xx -c -I../Core/Inc -I../Core/Inc/freertos_inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src-2f-freertos_src

clean-Core-2f-Src-2f-freertos_src:
	-$(RM) ./Core/Src/freertos_src/event_groups.cyclo ./Core/Src/freertos_src/event_groups.d ./Core/Src/freertos_src/event_groups.o ./Core/Src/freertos_src/event_groups.su ./Core/Src/freertos_src/heap_4.cyclo ./Core/Src/freertos_src/heap_4.d ./Core/Src/freertos_src/heap_4.o ./Core/Src/freertos_src/heap_4.su ./Core/Src/freertos_src/list.cyclo ./Core/Src/freertos_src/list.d ./Core/Src/freertos_src/list.o ./Core/Src/freertos_src/list.su ./Core/Src/freertos_src/port.cyclo ./Core/Src/freertos_src/port.d ./Core/Src/freertos_src/port.o ./Core/Src/freertos_src/port.su ./Core/Src/freertos_src/queue.cyclo ./Core/Src/freertos_src/queue.d ./Core/Src/freertos_src/queue.o ./Core/Src/freertos_src/queue.su ./Core/Src/freertos_src/stream_buffer.cyclo ./Core/Src/freertos_src/stream_buffer.d ./Core/Src/freertos_src/stream_buffer.o ./Core/Src/freertos_src/stream_buffer.su ./Core/Src/freertos_src/tasks.cyclo ./Core/Src/freertos_src/tasks.d ./Core/Src/freertos_src/tasks.o ./Core/Src/freertos_src/tasks.su ./Core/Src/freertos_src/timers.cyclo ./Core/Src/freertos_src/timers.d ./Core/Src/freertos_src/timers.o ./Core/Src/freertos_src/timers.su

.PHONY: clean-Core-2f-Src-2f-freertos_src
