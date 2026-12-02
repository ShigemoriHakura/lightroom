set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Re-runs of the toolchain file (CMake reconfigures) must still see the toolchain dir.
if(NOT ARM_GCC_BIN AND DEFINED ENV{ARM_GCC_BIN})
    set(ARM_GCC_BIN "$ENV{ARM_GCC_BIN}")
endif()
if(ARM_GCC_BIN)
    set(ENV{ARM_GCC_BIN} "${ARM_GCC_BIN}")
    set(ARM_GCC_BIN "${ARM_GCC_BIN}" CACHE PATH "arm-none-eabi-gcc bin directory")
endif()

set(CMAKE_C_COMPILER   "${ARM_GCC_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_ASM_COMPILER "${ARM_GCC_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_OBJCOPY      "${ARM_GCC_BIN}/arm-none-eabi-objcopy.exe")
set(CMAKE_SIZE         "${ARM_GCC_BIN}/arm-none-eabi-size.exe")

set(CPU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(CMAKE_C_FLAGS_INIT "${CPU_FLAGS} -ffunction-sections -fdata-sections -Wall -Wextra")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${CPU_FLAGS} -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs")
