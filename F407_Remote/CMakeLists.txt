cmake_minimum_required(VERSION 3.21)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi.cmake" CACHE FILEPATH "Arm GNU toolchain")
endif()
project(F407 LANGUAGES C ASM)

set(hal Drivers/STM32F4xx_HAL_Driver)
set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32F407IGHX_FLASH.ld")
set(cpu_flags -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

add_executable(F407
    Core/Startup/startup_stm32f407ighx.s
    Core/Src/main.c
    Core/Src/system_stm32f4xx.c
    Core/Src/stm32f4xx_it.c
    Core/Src/stm32f4xx_hal_msp.c
    Core/Src/syscalls.c
    Core/Src/sysmem.c
    Core/Src/m3508.c
    Core/Src/m3508_stm32f407.c
    Core/Src/practice.c
    Core/Src/practice_command.c
    Core/Src/motor_control.c
    Core/Src/speed_pi.c
    Core/Src/dbus_remote.c
    Core/Src/dbus_stm32f407.c
    "${hal}/Src/stm32f4xx_hal.c"
    "${hal}/Src/stm32f4xx_hal_can.c"
    "${hal}/Src/stm32f4xx_hal_uart.c"
    "${hal}/Src/stm32f4xx_hal_cortex.c"
    "${hal}/Src/stm32f4xx_hal_gpio.c"
    "${hal}/Src/stm32f4xx_hal_rcc.c"
)
set_target_properties(F407 PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${linker_script}")
target_compile_features(F407 PRIVATE c_std_99)
target_compile_definitions(F407 PRIVATE STM32F407xx USE_HAL_DRIVER HSE_VALUE=12000000U)
target_include_directories(F407 PRIVATE Core/Inc)
target_include_directories(F407 SYSTEM PRIVATE
    "${hal}/Inc" Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32F4xx/Include
)
target_compile_options(F407 PRIVATE ${cpu_flags} -g3 -Og -ffunction-sections -fdata-sections
    $<$<COMPILE_LANGUAGE:C>:-Wall;-Wextra>
)
target_link_options(F407 PRIVATE ${cpu_flags} --specs=nano.specs --specs=nosys.specs
    -T "${linker_script}" -Wl,--gc-sections
)
add_custom_command(TARGET F407 POST_BUILD
    COMMAND "${ARM_OBJCOPY}" -O ihex "$<TARGET_FILE:F407>" "$<TARGET_FILE_DIR:F407>/F407.hex"
    VERBATIM
)

find_program(OPENOCD_EXECUTABLE openocd HINTS "E:/OpenOCD/bin")
if(OPENOCD_EXECUTABLE)
    get_filename_component(openocd_bin "${OPENOCD_EXECUTABLE}" DIRECTORY)
    configure_file(cmake/cboard-stlink.cfg cboard-stlink.cfg COPYONLY)
    add_custom_target(flash
        COMMAND "${OPENOCD_EXECUTABLE}" -s "${openocd_bin}/../share/openocd/scripts"
                -f cboard-stlink.cfg -c "program $<TARGET_FILE_NAME:F407> verify reset exit"
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:F407>"
        DEPENDS F407
        USES_TERMINAL
        VERBATIM
    )
endif()
