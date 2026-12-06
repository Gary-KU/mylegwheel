# CMake toolchain file for STM32H723 (ARM Cortex-M7) using arm-none-eabi-gcc

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

find_program(ARM_GCC_EXECUTABLE arm-none-eabi-gcc REQUIRED)
find_program(ARM_OBJCOPY_EXECUTABLE arm-none-eabi-objcopy REQUIRED)
find_program(ARM_SIZE_EXECUTABLE arm-none-eabi-size REQUIRED)

set(CMAKE_C_COMPILER ${ARM_GCC_EXECUTABLE})
set(CMAKE_ASM_COMPILER ${ARM_GCC_EXECUTABLE})

set(CPU_FLAGS "-mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb")

set(CMAKE_C_FLAGS_INIT "${CPU_FLAGS} -ffunction-sections -fdata-sections -Wall")
set(CMAKE_ASM_FLAGS_INIT "${CPU_FLAGS} -x assembler-with-cpp")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${CPU_FLAGS} --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,--print-memory-usage")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
