// comm_safety.h - entry point of the communication + safety module
//
// Call once from main(), before vTaskStartScheduler():
//     comm_safety_start();
//
// It creates two FreeRTOS tasks, both pinned to core 1 so core 0 stays free for the
// chassis control loop:
//   comm   (10 Hz): Wi-Fi access point, UDP / WebSocket / BLE receive, status broadcast,
//                   RSSI filtering, statistics on the console every 5 s
//   safety (50 Hz): sensors -> recall -> safety state machine -> chassis_set_velocity()
//
// The car runs its own access point. Clients join it and open http://192.168.4.1
// (web page) or send UDP frames to 192.168.4.1:4242. BLE clients connect to "PicoCar".
#pragma once

#ifndef WIFI_AP_SSID
#define WIFI_AP_SSID  "PicoCar"
#endif
#ifndef WIFI_AP_PASS
#define WIFI_AP_PASS  "ece5730car"   // WPA2 needs at least 8 characters
#endif
#define COMM_UDP_PORT 4242

void comm_safety_start(void);
