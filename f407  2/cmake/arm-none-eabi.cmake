set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m4)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

find_program(ARM_GCC arm-none-eabi-gcc
    HINTS "E:/enviroment/enviroment/arm/bin" "E:/CLion/CLion 2026.2.2/arm/bin"
    REQUIRED
)
get_filename_component(ARM_TOOL_DIR "${ARM_GCC}" DIRECTORY)
find_program(ARM_OBJCOPY arm-none-eabi-objcopy HINTS "${ARM_TOOL_DIR}" REQUIRED)
set(CMAKE_C_COMPILER "${ARM_GCC}")
set(CMAKE_ASM_COMPILER "${ARM_GCC}")
