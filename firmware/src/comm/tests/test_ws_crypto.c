// test_ws_crypto.c - SHA-1 / Base64 / Sec-WebSocket-Accept (runs on a PC; see tests/run_tests.py)
#include <stdio.h>
#include <string.h>
#include "ws_crypto.h"

int main(void) {
    int fails = 0;
    uint8_t d[20]; char hex[41], b64[64];

    sha1((const uint8_t *)"abc", 3, d);
    for (int i = 0; i < 20; i++) sprintf(hex + 2 * i, "%02x", d[i]);
    if (strcmp(hex, "a9993e364706816aba3e25717850c26c9cd0d89d")) { printf("FAIL sha1 abc: %s\n", hex); fails++; }

    const char *m = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";   // 56 bytes: exercises the padding boundary
    sha1((const uint8_t *)m, strlen(m), d);
    for (int i = 0; i < 20; i++) sprintf(hex + 2 * i, "%02x", d[i]);
    if (strcmp(hex, "84983e441c3bd26ebaae4aa1f95129e5e54670f1")) { printf("FAIL sha1 56B: %s\n", hex); fails++; }

    base64_encode((const uint8_t *)"Man", 3, b64);  if (strcmp(b64, "TWFu"))  { printf("FAIL b64 Man\n"); fails++; }
    base64_encode((const uint8_t *)"Ma", 2, b64);   if (strcmp(b64, "TWE="))  { printf("FAIL b64 Ma\n");  fails++; }
    base64_encode((const uint8_t *)"M", 1, b64);    if (strcmp(b64, "TQ=="))  { printf("FAIL b64 M\n");   fails++; }

    // the example from RFC 6455 section 1.3
    char acc[29];
    const char *k = "dGhlIHNhbXBsZSBub25jZQ==";
    ws_accept_key(k, strlen(k), acc);
    if (strcmp(acc, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")) { printf("FAIL accept: %s\n", acc); fails++; }

    printf(fails ? "%d FAILED\n" : "all ws crypto tests passed\n", fails);
    return fails != 0;
}
