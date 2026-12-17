# comm.cmake - adds the communication + safety module to a firmware target
#
# Top-level CMakeLists.txt, after add_executable(cambot ...):
#     include(firmware/src/comm/comm.cmake)
#     cambot_add_comm(cambot)
# and in main(), before vTaskStartScheduler():
#     comm_safety_start();

set(CAMBOT_COMM_DIR ${CMAKE_CURRENT_LIST_DIR})

function(cambot_add_comm target)
    set(d ${CAMBOT_COMM_DIR})
    target_sources(${target} PRIVATE
        ${d}/comm_safety.c          # the two tasks; wires everything below together
        ${d}/protocol.c             # frame format + CRC
        ${d}/link_arbiter.c         # Wi-Fi / BLE dual-link arbitration
        ${d}/rssi_filter.c          # RSSI Kalman filter + distance model
        ${d}/safety_logic.c         # link timeout + collision avoidance state machine
        ${d}/recall.c               # drive back to the phone
        ${d}/sensors.c              # ultrasonic + VL6180 drivers
        ${d}/odometry.c
        ${d}/nav.c
        ${d}/ekf.c                  # [nav] phone position estimate
        ${d}/buzzer.c               # alerts
        ${d}/ble_link.c             # BLE GATT server
        ${d}/net/dhcpserver.c       # DHCP for the access point
        ${d}/net/web_server.c       # HTTP + WebSocket server for the control page
        ${d}/net/web_proto.c
        ${d}/net/ws_crypto.c
    )
    target_include_directories(${target} PRIVATE ${d} ${d}/net ${d}/config)

    # The Wi-Fi driver's background task runs on core 1 too, away from the chassis loop on core 0.
    target_compile_definitions(${target} PRIVATE ASYNC_CONTEXT_DEFAULT_FREERTOS_TASK_CORE_AFFINITY=0x2)

    # Plain signature to match the top-level target_link_libraries(cambot ...) call.
    target_link_libraries(${target}
        pico_cyw43_arch_lwip_sys_freertos   # Wi-Fi + lwIP, FreeRTOS flavour
        pico_btstack_ble                    # BLE stack
        pico_btstack_cyw43                  # BTstack on the CYW43 chip
        hardware_i2c                        # VL6180
        hardware_pwm                        # passive piezo buzzer
    )

    # car.gatt -> car.h (GATT database); needs Python at build time
    pico_btstack_make_gatt_header(${target} PRIVATE "${d}/car.gatt")
endfunction()
