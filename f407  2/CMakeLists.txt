cmake_minimum_required(VERSION 3.21)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi.cmake"
        CACHE FILEPATH "Arm GNU toolchain")
endif()
project(F407MotorTriangle LANGUAGES C ASM)

set(hal Drivers/STM32F4xx_HAL_Driver)
set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32F407IGHX_FLASH.ld")
set(cpu_flags -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

add_executable(F407MotorTriangle
    Core/Startup/startup_stm32f407ighx.s
    Core/Src/main.c
    Core/Src/motor_triangle.c
    Core/Src/system_stm32f4xx.c
    Core/Src/stm32f4xx_it.c
    Core/DJI_motor/dji_motor.c
    "${hal}/Src/stm32f4xx_hal.c"
    "${hal}/Src/stm32f4xx_hal_can.c"
    "${hal}/Src/stm32f4xx_hal_cortex.c"
    "${hal}/Src/stm32f4xx_hal_gpio.c"
    "${hal}/Src/stm32f4xx_hal_rcc.c"
    "${hal}/Src/stm32f4xx_hal_pwr.c"
)
set_target_properties(F407MotorTriangle PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${linker_script}")
target_compile_features(F407MotorTriangle PRIVATE c_std_11)
target_compile_definitions(F407MotorTriangle PRIVATE
    STM32F407xx USE_HAL_DRIVER HSE_VALUE=12000000U
)
target_include_directories(F407MotorTriangle PRIVATE
    Core/Inc Core/DJI_motor
    "${hal}/Inc" Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32F4xx/Include
)
target_compile_options(F407MotorTriangle PRIVATE ${cpu_flags} -g3 -Og
    -ffunction-sections -fdata-sections -Wall -Wextra
)
target_link_options(F407MotorTriangle PRIVATE ${cpu_flags} --specs=nano.specs
    --specs=nosys.specs -T "${linker_script}" -Wl,--gc-sections
)

find_program(OPENOCD_EXECUTABLE openocd HINTS "E:/OpenOCD/bin")
if(OPENOCD_EXECUTABLE)
    get_filename_component(openocd_bin "${OPENOCD_EXECUTABLE}" DIRECTORY)
    configure_file(cmake/cboard-stlink.cfg cboard-stlink.cfg COPYONLY)
    add_custom_target(flash
        COMMAND "${OPENOCD_EXECUTABLE}" -s "${openocd_bin}/../share/openocd/scripts"
            -f cboard-stlink.cfg
            -c "program $<TARGET_FILE_NAME:F407MotorTriangle> verify reset exit"
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:F407MotorTriangle>"
        DEPENDS F407MotorTriangle
        USES_TERMINAL VERBATIM
    )
endif()
