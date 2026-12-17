// web_proto.h - HTTP request parsing and WebSocket frame coding (pure C, no lwIP; PC-testable)
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// ---------- HTTP ----------
typedef enum { HTTP_INCOMPLETE, HTTP_PAGE, HTTP_WS_UPGRADE, HTTP_NOT_FOUND, HTTP_BAD } http_req_t;

// Parse an HTTP request header (buf need not be NUL-terminated).
// For a WebSocket upgrade, copy Sec-WebSocket-Key into key (at most key_cap-1 bytes, NUL-terminated).
// *consumed = total header length (up to and including \r\n\r\n).
http_req_t http_parse(const uint8_t *buf, size_t len, char *key, size_t key_cap, size_t *consumed);

// ---------- WebSocket ----------
enum { WS_OP_CONT = 0, WS_OP_TEXT = 1, WS_OP_BIN = 2, WS_OP_CLOSE = 8, WS_OP_PING = 9, WS_OP_PONG = 10 };

typedef enum { WS_NEED_MORE, WS_FRAME, WS_ERROR } ws_result_t;

// Decode one frame from buf (unmasks in place). On success *payload points into buf and *consumed is the frame length.
ws_result_t ws_decode(uint8_t *buf, size_t len, uint8_t *opcode,
                      uint8_t **payload, size_t *plen, size_t *consumed);

// Encode a server -> browser frame (unmasked). Returns bytes written; out needs at least plen + 4.
size_t ws_encode(uint8_t opcode, const uint8_t *payload, size_t plen, uint8_t *out);
