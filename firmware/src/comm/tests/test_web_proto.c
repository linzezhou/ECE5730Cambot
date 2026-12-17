// test_web_proto.c - HTTP upgrade parsing and WebSocket framing (runs on a PC; see tests/run_tests.py)
#include <stdio.h>
#include <string.h>
#include "web_proto.h"

static int fails, total;
#define CHECK(c) do { total++; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void) {
    char key[64]; size_t used;

    const char *page = "GET / HTTP/1.1\r\nHost: 192.168.4.1\r\nAccept: */*\r\n\r\n";
    CHECK(http_parse((const uint8_t *)page, strlen(page), key, sizeof key, &used) == HTTP_PAGE);
    CHECK(used == strlen(page));

    const char *half = "GET / HTTP/1.1\r\nHost: 192.1";
    CHECK(http_parse((const uint8_t *)half, strlen(half), key, sizeof key, &used) == HTTP_INCOMPLETE);

    const char *ws = "GET /ws HTTP/1.1\r\nHost: 192.168.4.1\r\nUpgrade: websocket\r\n"
                     "Connection: Upgrade\r\nsec-websocket-key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                     "Sec-WebSocket-Version: 13\r\n\r\n";
    CHECK(http_parse((const uint8_t *)ws, strlen(ws), key, sizeof key, &used) == HTTP_WS_UPGRADE);
    CHECK(strcmp(key, "dGhlIHNhbXBsZSBub25jZQ==") == 0);

    const char *fav = "GET /favicon.ico HTTP/1.1\r\n\r\n";
    CHECK(http_parse((const uint8_t *)fav, strlen(fav), key, sizeof key, &used) == HTTP_NOT_FOUND);

    const char *post = "POST / HTTP/1.1\r\n\r\n";
    CHECK(http_parse((const uint8_t *)post, strlen(post), key, sizeof key, &used) == HTTP_BAD);

    // masked binary frame from a browser: payload = 01 02 03, mask = 11 22 33 44
    uint8_t f[] = {0x82, 0x83, 0x11, 0x22, 0x33, 0x44, 0x01 ^ 0x11, 0x02 ^ 0x22, 0x03 ^ 0x33};
    uint8_t op, *pl; size_t plen;
    CHECK(ws_decode(f, 5, &op, &pl, &plen, &used) == WS_NEED_MORE);       // incomplete
    CHECK(ws_decode(f, sizeof f, &op, &pl, &plen, &used) == WS_FRAME);
    CHECK(op == WS_OP_BIN && plen == 3 && used == sizeof f);
    CHECK(pl[0] == 1 && pl[1] == 2 && pl[2] == 3);

    // server frame encode, then decode it back
    uint8_t out[300], data[200];
    for (int i = 0; i < 200; i++) data[i] = (uint8_t)i;
    size_t n = ws_encode(WS_OP_BIN, data, 11, out);
    CHECK(n == 13 && out[0] == 0x82 && out[1] == 11);
    n = ws_encode(WS_OP_BIN, data, 200, out);                             // uses the 126 extended length
    CHECK(n == 204 && out[1] == 126 && out[2] == 0 && out[3] == 200);
    CHECK(ws_decode(out, n, &op, &pl, &plen, &used) == WS_FRAME && plen == 200 && pl[199] == 199);

    printf("%d / %d checks passed\n", total - fails, total);
    return fails != 0;
}
