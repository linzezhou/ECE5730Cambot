cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME "C:")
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

set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

# FreeRTOS-Kernel (Raspberry Pi fork, git submodule). Must come before pico_sdk_init().
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/lib/FreeRTOS-Kernel)
include(FreeRTOS_Kernel_import.cmake)

project(cambot C CXX ASM)

pico_sdk_init()

add_executable(cambot
    firmware/src/main.c
    firmware/src/tasks/wheel_loop.c
    firmware/src/drivers/motor.c
    firmware/src/drivers/encoder.c
    firmware/src/control/pi.c
    firmware/src/control/diff_drive.c
    firmware/src/tasks/motion.c
    firmware/src/tasks/console.c
)

pico_generate_pio_header(cambot ${CMAKE_CURRENT_LIST_DIR}/firmware/src/drivers/quadrature_encoder.pio)

# Wheel-loop trigger: hardware timer (default) or RTOS tick, for jitter comparison.
option(CAMBOT_WHEEL_TICK_TRIGGER "Drive the wheel loop from vTaskDelayUntil instead of a hardware timer" OFF)
if (CAMBOT_WHEEL_TICK_TRIGGER)
    target_compile_definitions(cambot PRIVATE CAMBOT_WHEEL_TICK_TRIGGER=1)
endif()

# Bench test: step sequence starts 3 s after boot. Never for normal use.
#   OFF (default) | DUTY: open-loop duty steps | SPEED: closed-loop speed steps
set(CAMBOT_MOTOR_TEST OFF CACHE STRING "Motor bench test after boot: OFF, DUTY or SPEED")
set_property(CACHE CAMBOT_MOTOR_TEST PROPERTY STRINGS OFF DUTY SPEED)
if (CAMBOT_MOTOR_TEST STREQUAL "DUTY")
    target_compile_definitions(cambot PRIVATE CAMBOT_MOTOR_TEST=1)
elseif (CAMBOT_MOTOR_TEST STREQUAL "SPEED")
    target_compile_definitions(cambot PRIVATE CAMBOT_MOTOR_TEST=2)
elseif (NOT CAMBOT_MOTOR_TEST STREQUAL "OFF")
    message(FATAL_ERROR "CAMBOT_MOTOR_TEST must be OFF, DUTY or SPEED (got '${CAMBOT_MOTOR_TEST}')")
endif()

# FreeRTOSConfig.h lives in config/; the kernel picks it up via the target's include path.
target_include_directories(cambot PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/firmware/config
    ${CMAKE_CURRENT_LIST_DIR}/firmware/src
)

target_link_libraries(cambot
    pico_stdlib
    hardware_pio
    hardware_pwm
    hardware_watchdog
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)

# Communication + safety module (Wi-Fi, BLE, web page, sensors, recall)
include(firmware/src/comm/comm.cmake)
cambot_add_comm(cambot)

# [gimbal] Pitch + roll gimbal (lib/foc_control, from xg_dev). Pins: "plan A" in foc_pwm.h
# (pitch GP0/GP1/GP9, roll GP28/GP26/GP27); both MPU6050s on I2C1 GP14/GP15 (0x68 / 0x69), shared with the VL6180s.
include(lib/foc_control/gimbal.cmake)
target_compile_definitions(cambot PRIVATE GIMBAL_ROBOT_PINS=1)
target_link_libraries(cambot cambot_gimbal)

# [gimbal] The logic-analyser timing markers (GP9 wheel, GP26 IMU, GP27 heading) share pins
# with the gimbal, so they are off by default. ON = markers back, gimbal not started.
option(CAMBOT_WHEEL_MARKER "Timing markers on GP9/GP26/GP27 (the gimbal is not started)" OFF)
if (CAMBOT_WHEEL_MARKER)
    target_compile_definitions(cambot PRIVATE CAMBOT_WHEEL_MARKER=1)
endif()

# stdio on UART0 (GP0/GP1) -> Debug Probe
pico_enable_stdio_uart(cambot 0)
pico_enable_stdio_usb(cambot 1)

pico_add_extra_outputs(cambot)
