// ws_crypto.h - SHA-1 and Base64 for the WebSocket handshake (pure C, PC-testable)
#pragma once
#include <stdint.h>
#include <stddef.h>

void sha1(const uint8_t *data, size_t len, uint8_t out[20]);

// Returns characters written (excluding the NUL); out needs at least 4*ceil(len/3)+1 bytes
size_t base64_encode(const uint8_t *in, size_t len, char *out);

// Sec-WebSocket-Accept = base64(sha1(key + GUID)); out needs at least 29 bytes
void ws_accept_key(const char *client_key, size_t key_len, char out[29]);
