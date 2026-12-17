// web_server.h - web control page: HTTP serves the page, WebSocket carries frames both ways
//
// After joining the PicoCar access point, open http://192.168.4.1 in a browser.
// The page sends binary command frames over ws://192.168.4.1/ws (same format as UDP and BLE),
// and the car pushes status frames back to every open page.
#pragma once
#include <stdint.h>
#include <stddef.h>

// Called for every WebSocket binary message (expected to be a command frame), in lwIP context.
typedef void (*web_rx_cb_t)(const uint8_t *data, size_t len);

// Call once after cyw43_arch_init() and after the access point is up
void web_server_init(web_rx_cb_t on_rx);

// Push a frame to every connected page. Safe from any task (takes the lwIP lock).
void web_server_broadcast(const uint8_t *data, size_t len);

// Number of pages currently connected
int web_server_clients(void);
