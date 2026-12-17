// ble_link.h - BLE link: GATT server advertising as "PicoCar"
//
// A connected client:
//   writes command frames to characteristic 6E400002 (same frame format as UDP / WebSocket)
//   subscribes to notifications on 6E400003 to receive status frames
// The car also reads the link RSSI every 20 ms; recall uses it to find the phone.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// Called with every write to the command characteristic, in BTstack context (core 1).
typedef void (*ble_rx_cb_t)(const uint8_t *data, size_t len);

// Call once after cyw43_arch_init().
void ble_link_init(ble_rx_cb_t on_rx);

// Send a status frame (only if a client is connected and subscribed). Safe from any task.
void ble_link_send(const uint8_t *data, size_t len);

// Latest RSSI (dBm) and when it was read (ms since boot). False if not connected or not read yet.
bool ble_link_get_rssi(int8_t *rssi, uint32_t *t_ms);

// Non-zero while a client is connected.
int ble_link_connected(void);
