cmake_minimum_required(VERSION 3.22)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
project(psu_bootloader C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_executable(psu_bootloader
    main.c
    ../startup_stm32f103xb.s
)

target_include_directories(psu_bootloader PRIVATE
    ../Drivers/CMSIS/Device/ST/STM32F1xx/Include
    ../Drivers/CMSIS/Include
)
target_compile_definitions(psu_bootloader PRIVATE STM32F103xB)
target_compile_options(psu_bootloader PRIVATE
    -mcpu=cortex-m3 -mthumb -Os -ffunction-sections -fdata-sections
    -Wall -Wextra -Werror
)
target_link_options(psu_bootloader PRIVATE
    -mcpu=cortex-m3 -mthumb
    -T${CMAKE_CURRENT_SOURCE_DIR}/bootloader.ld
    --specs=nano.specs --specs=nosys.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/psu_bootloader.map
    -Wl,--print-memory-usage
)

find_program(ARM_OBJCOPY arm-none-eabi-objcopy REQUIRED)
find_program(ARM_SIZE arm-none-eabi-size REQUIRED)
add_custom_command(TARGET psu_bootloader POST_BUILD
    COMMAND ${ARM_OBJCOPY} -O binary $<TARGET_FILE:psu_bootloader>
            ${CMAKE_CURRENT_BINARY_DIR}/psu_bootloader.bin
    COMMAND ${ARM_SIZE} $<TARGET_FILE:psu_bootloader>
    COMMENT "Generating bootloader binary"
)
