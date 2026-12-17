# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")   # pico2 = gimbal's own board; pico2_w = robot's board
# Pin map (foc_pwm.h / sensor_i2c.h): 1 = robot pin map (works on pico2 and pico2_w), 0 = old own-board wiring
set(GIMBAL_ROBOT_PINS 1 CACHE STRING "Use the robot (1) or bench (0) pin map")

cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

# FreeRTOS-Kernel (git submodule of CamBot), same kernel and FreeRTOSConfig.h as the robot firmware.
# Must come before pico_sdk_init().
set(CAMBOT_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)
set(FREERTOS_KERNEL_PATH ${CAMBOT_ROOT}/lib/FreeRTOS-Kernel)
include(${CAMBOT_ROOT}/FreeRTOS_Kernel_import.cmake)

# Project name must match the executable name so "Run Project" flashes build/foc_control.elf
project(foc_control C CXX ASM)

pico_sdk_init()
include(gimbal.cmake)

add_executable(foc_control foc_control.c)

# Wiring and the common 400 kHz bus rate are defined in sensor_i2c.h.
# FreeRTOSConfig.h is shared with the robot firmware (firmware/config).
target_include_directories(foc_control PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CAMBOT_ROOT}/firmware/config)

target_link_libraries(foc_control
    cambot_gimbal
    pico_stdlib
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4)

target_compile_definitions(foc_control PRIVATE GIMBAL_ROBOT_PINS=${GIMBAL_ROBOT_PINS})

pico_enable_stdio_usb(foc_control 1)    # serial terminal over USB CDC
pico_enable_stdio_uart(foc_control 0)

pico_add_extra_outputs(foc_control)     # uf2 / hex / bin / map
