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
set(PICO_BOARD pico2 CACHE STRING "Board type")

# cmake version
cmake_minimum_required(VERSION 3.13)

# include the sdk.cmake file
include(pico_sdk_import.cmake)

# NOTE: the VS Code "Run Project" button flashes build/<project name>.elf,
# so the project name must stay equal to the daily firmware target (MPU6050_IMU).
project(MPU6050_IMU C CXX ASM)

# initialize the sdk
pico_sdk_init()

# ---- IMU component (driver + imu + flash storage) and filter ----
add_library(imu_common INTERFACE)
target_sources(imu_common INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/mpu6050.c
    ${CMAKE_CURRENT_LIST_DIR}/imu.c
    ${CMAKE_CURRENT_LIST_DIR}/imu_cal.c
    ${CMAKE_CURRENT_LIST_DIR}/imu_filter.c)
target_include_directories(imu_common INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(imu_common INTERFACE
    pico_stdlib
    pico_flash
    hardware_flash
    hardware_i2c)

# helper: common settings for each firmware
function(imu_firmware name)
    target_link_libraries(${name} imu_common pico_bootsel_via_double_reset)
    pico_enable_stdio_usb(${name} 1)    # USB virtual serial port
    pico_enable_stdio_uart(${name} 0)   # no UART on GPIO pins
    pico_add_extra_outputs(${name})     # uf2 / hex / bin / map
endfunction()

# ---- daily firmware (default for "Run Project") ----
add_executable(MPU6050_IMU imu_demo.c)
imu_firmware(MPU6050_IMU)

# ---- calibration & stability test firmware ----
add_executable(MPU6050_CAL imu_cal_tool.c)
imu_firmware(MPU6050_CAL)
