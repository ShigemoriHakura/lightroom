cmake_minimum_required(VERSION 3.20)

# Default to the bundled arm-none-eabi toolchain file when none is given.
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi-samg55.cmake" CACHE FILEPATH "")
endif()
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE MinSizeRel CACHE STRING "" FORCE)
endif()

project(lightroom_tracker C ASM)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(COMMON_DIR "${CMAKE_CURRENT_LIST_DIR}/../common")
set(LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/linker/samg55_watchman.ld")
set(PACK_TOOL "${CMAKE_CURRENT_LIST_DIR}/tools/pack_watchman_fw.py")
set(TRACKER_SERIAL "" CACHE STRING "Physical tracker serial for the flash target, e.g. 2FBFF859 (empty = the only attached tracker)")

set(TRACKER_INCLUDES
    "${CMAKE_CURRENT_LIST_DIR}/include/board"
    "${CMAKE_CURRENT_LIST_DIR}/include/hal"
    "${CMAKE_CURRENT_LIST_DIR}/include/drivers"
    "${CMAKE_CURRENT_LIST_DIR}/include/app"
    "${COMMON_DIR}/protocol"
    "${COMMON_DIR}/solver"
)

set(HAL_SOURCES
    src/startup/startup_samg55.c
    src/hal/hal_system.c
    src/hal/hal_clock.c
    src/hal/hal_pio.c
    src/hal/hal_uart.c
    src/hal/hal_spi.c
    src/hal/hal_twi.c
    src/hal/hal_flash.c
    src/lib/miniz_inflate.c
)

set(SOLVER_SOURCES
    "${COMMON_DIR}/solver/lr_math.c"
    "${COMMON_DIR}/solver/lr_reproject.c"
    "${COMMON_DIR}/solver/lr_ootx.c"
    "${COMMON_DIR}/solver/lr_lh1_tdm.c"
    "${COMMON_DIR}/solver/lr_lh2_sob.c"
    "${COMMON_DIR}/solver/lr_posesolve.c"
    "${COMMON_DIR}/solver/lr_basecal.c"
    "${COMMON_DIR}/solver/lr_ekf.c"
    "${COMMON_DIR}/solver/lr_engine.c"
)

# add_tracker_image(<name> <sources...>): ELF + BIN + bootloader-loadable .fw
function(add_tracker_image name)
    add_executable(${name}.elf ${ARGN})
    target_include_directories(${name}.elf PRIVATE ${TRACKER_INCLUDES})
    target_compile_options(${name}.elf PRIVATE -Os -Wall -Wextra -Wno-unused-parameter)
    target_link_options(${name}.elf PRIVATE
        -T "${LINKER_SCRIPT}"
        -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${name}.map
        -Wl,--print-memory-usage
    )
    set_target_properties(${name}.elf PROPERTIES LINK_DEPENDS "${LINKER_SCRIPT}")
    target_link_libraries(${name}.elf PRIVATE m)
    add_custom_command(TARGET ${name}.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}.elf> ${CMAKE_CURRENT_BINARY_DIR}/${name}.bin
        COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:${name}.elf>
        COMMAND ${Python3_EXECUTABLE} ${PACK_TOOL} ${CMAKE_CURRENT_BINARY_DIR}/${name}.bin ${CMAKE_CURRENT_BINARY_DIR}/${name}.fw
        COMMENT "Packing ${name}.fw for the Watchman v3 bootloader"
        VERBATIM
    )
endfunction()

# Main application: raw Watchman reports + on-tracker 6DOF solver
add_tracker_image(lightroom_tracker
    ${HAL_SOURCES}
    src/drivers/drv_ice40.c
    src/drivers/drv_imu.c
    src/drivers/drv_radio_spi.c
    src/drivers/drv_usb_hid.c
    src/app/timebase.c
    src/app/led_policy.c
    src/app/main.c
    ${SOLVER_SOURCES}
)

# Isolated hardware diagnostic image (Feature 0x1C / 0x1D probes)
add_tracker_image(lightroom_diag
    ${HAL_SOURCES}
    src/drivers/drv_ice40.c
    src/drivers/drv_usb_hid.c
    src/diag/diag_main.c
    ${SOLVER_SOURCES}
)

# cmake --build build/tracker --target flash  (enter bootloader + update application)
add_custom_target(flash
    COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_LIST_DIR}/tools/flash_tracker.py"
            --serial "${TRACKER_SERIAL}" "${CMAKE_CURRENT_BINARY_DIR}/lightroom_tracker.fw"
    DEPENDS lightroom_tracker.elf
    USES_TERMINAL
    VERBATIM
)
