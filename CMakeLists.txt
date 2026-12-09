cmake_minimum_required(VERSION 3.20)
project(MyLegwheel C ASM)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(MYLEGWHEEL_PROFILE "foc-group" CACHE STRING
    "Firmware build profile: foc-group, foc-current, foc-group-bench, read-only")

# =============================================================================
# Layered Source Collection
# =============================================================================
file(GLOB CORE_SRCS
    Core/Src/*.c
)

file(GLOB APP_TASK_SRCS
    App/Tasks/Src/*.c
)

file(GLOB APP_SERVICE_SRCS
    App/Services/Src/*.c
)

file(GLOB APP_PROTOCOL_SRCS
    App/Protocol/Src/*.c
)

file(GLOB BSP_SRCS
    BSP/BMI088/Src/*.c
    BSP/DWT/Src/*.c
    BSP/Peripherals/Src/*.c
)

file(GLOB ALGO_SRCS
    Algorithms/Attitude/Src/*.c
    Algorithms/PID/Src/*.c
)

file(GLOB CONTROL_SRCS
    Control/WheelLeg/Src/*.c
)

file(GLOB USB_SRCS
    USB_DEVICE/App/*.c
    USB_DEVICE/Target/*.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/*.c
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/*.c
)

set(FREERTOS_SRCS
    Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    Middlewares/Third_Party/FreeRTOS/Source/list.c
    Middlewares/Third_Party/FreeRTOS/Source/queue.c
    Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    Middlewares/Third_Party/FreeRTOS/Source/timers.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
)

set(HAL_SRCS
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c
)

set(STARTUP_SRC
    Drivers/CMSIS/Device/ST/STM32H7xx/Source/Templates/gcc/startup_stm32h723xx.s
)

# =============================================================================
# Firmware Target
# =============================================================================
add_executable(${PROJECT_NAME}.elf
    ${STARTUP_SRC}
    ${CORE_SRCS}
    ${APP_TASK_SRCS}
    ${APP_SERVICE_SRCS}
    ${APP_PROTOCOL_SRCS}
    ${BSP_SRCS}
    ${ALGO_SRCS}
    ${CONTROL_SRCS}
    ${USB_SRCS}
    ${FREERTOS_SRCS}
    ${HAL_SRCS}
)

target_include_directories(${PROJECT_NAME}.elf PRIVATE
    Core/Inc
    App/Tasks/Inc
    App/Services/Inc
    App/Protocol/Inc
    BSP/Peripherals/Inc
    BSP/BMI088/Inc
    BSP/DWT/Inc
    Algorithms/Attitude/Inc
    Algorithms/PID/Inc
    Control/WheelLeg/Inc
    USB_DEVICE/App
    USB_DEVICE/Target
    Drivers/STM32H7xx_HAL_Driver/Inc
    Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32H7xx/Include
    Drivers/CMSIS/Include
    Drivers/CMSIS/DSP/Include
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
)

target_compile_definitions(${PROJECT_NAME}.elf PRIVATE
    USE_PWR_LDO_SUPPLY
    USE_HAL_DRIVER
    STM32H723xx
    ARM_MATH_CM7
    __FPU_PRESENT=1U
    ARM_MATH_MATRIX_CHECK
    ARM_MATH_ROUNDING
    MYLEGWHEEL_A1_CURRENT=1
)

if(MYLEGWHEEL_PROFILE STREQUAL "foc-group")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE
        MOTOR_FOC_GROUP_CURRENT=1
        BOARD_FEEDBACK_STARTUP_SOUND=0
        BOARD_FEEDBACK_STATUS_SOUND=0
        BALANCE_WHEEL_DOB_ENABLE=1
        BALANCE_ROLL_ENABLE=1
    )
elseif(MYLEGWHEEL_PROFILE STREQUAL "foc-group-bench")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE
        MOTOR_FOC_GROUP_CURRENT=1
        MOTOR_FOC_GROUP_BENCH=1
    )
elseif(MYLEGWHEEL_PROFILE STREQUAL "foc-current")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE
        MOTOR_FOC_GROUP_CURRENT=0
    )
elseif(MYLEGWHEEL_PROFILE STREQUAL "read-only")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE
        MOTOR_FOC_GROUP_CURRENT=0
        ROBOT_DEFAULT_FEEDBACK_ONLY=1
        ROBOT_TELEMETRY_READ_ONLY_BUILD=1
        MOTOR_COMMAND_TX_ENABLED=0
    )
else()
    message(FATAL_ERROR "Unknown MYLEGWHEEL_PROFILE: ${MYLEGWHEEL_PROFILE}")
endif()

target_compile_options(${PROJECT_NAME}.elf PRIVATE
    $<$<COMPILE_LANGUAGE:C>:-O2 -g3>
)

set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/cmake/STM32H723VGTx_FLASH.ld")
target_link_options(${PROJECT_NAME}.elf PRIVATE
    -T${LINKER_SCRIPT}
    -Wl,-Map=${CMAKE_BINARY_DIR}/${PROJECT_NAME}.map,--cref
)
target_link_libraries(${PROJECT_NAME}.elf PRIVATE m)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
    COMMAND ${ARM_OBJCOPY_EXECUTABLE} -O ihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.hex
    COMMAND ${ARM_OBJCOPY_EXECUTABLE} -O binary $<TARGET_FILE:${PROJECT_NAME}.elf> ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.bin
    COMMAND ${ARM_SIZE_EXECUTABLE} $<TARGET_FILE:${PROJECT_NAME}.elf>
    COMMENT "Generating HEX/BIN firmware images and printing size"
)
