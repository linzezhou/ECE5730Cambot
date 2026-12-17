# Compile these tasks with the owning firmware's FreeRTOSConfig.h and pin map.
add_library(cambot_gimbal INTERFACE)
target_sources(cambot_gimbal INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/gimbal.c
    ${CMAKE_CURRENT_LIST_DIR}/foc.c
    ${CMAKE_CURRENT_LIST_DIR}/foc_pwm.c
    ${CMAKE_CURRENT_LIST_DIR}/i2c_bus.c
    ${CMAKE_CURRENT_LIST_DIR}/mpu6050.c
    ${CMAKE_CURRENT_LIST_DIR}/imu.c
    ${CMAKE_CURRENT_LIST_DIR}/base_imu.c
    ${CMAKE_CURRENT_LIST_DIR}/imu_cal.c
    ${CMAKE_CURRENT_LIST_DIR}/imu_filter.c)
target_include_directories(cambot_gimbal INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../../firmware/src)
target_link_libraries(cambot_gimbal INTERFACE pico_flash hardware_flash hardware_i2c hardware_pwm)
