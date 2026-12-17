#include <string.h>
#include <ctype.h>
#include "web_proto.h"

// Find needle in [p, end); returns its position or NULL
static const uint8_t *find(const uint8_t *p, const uint8_t *end, const char *needle) {
    size_t n = strlen(needle);
    for (; p + n <= end; p++)
        if (memcmp(p, needle, n) == 0) return p;
    return NULL;
}

// Case-insensitive header lookup; returns the start of the value (after ':' and spaces), *vlen = value length
static const uint8_t *find_header(const uint8_t *buf, const uint8_t *end, const char *name, size_t *vlen) {
    size_t n = strlen(name);
    for (const uint8_t *line = buf; line < end; ) {
        const uint8_t *eol = find(line, end, "\r\n");
        if (!eol) eol = end;
        if ((size_t)(eol - line) > n && line[n] == ':') {
            size_t i = 0;
            while (i < n && tolower(line[i]) == tolower((unsigned char)name[i])) i++;
            if (i == n) {
                const uint8_t *v = line + n + 1;
                while (v < eol && (*v == ' ' || *v == '\t')) v++;
                *vlen = (size_t)(eol - v);
                return v;
            }
        }
        line = eol + 2;
    }
    return NULL;
}

http_req_t http_parse(const uint8_t *buf, size_t len, char *key, size_t key_cap, size_t *consumed) {
    const uint8_t *end = buf + len;
    const uint8_t *hdr_end = find(buf, end, "\r\n\r\n");
    if (!hdr_end) return HTTP_INCOMPLETE;
    *consumed = (size_t)(hdr_end - buf) + 4;

    if (len < 5 || memcmp(buf, "GET ", 4) != 0) return HTTP_BAD;
    const uint8_t *path = buf + 4;
    const uint8_t *sp = find(path, hdr_end, " ");
    if (!sp) return HTTP_BAD;
    size_t plen = (size_t)(sp - path);

    size_t vlen;
    const uint8_t *k = find_header(buf, hdr_end + 2, "sec-websocket-key", &vlen);
    if (plen >= 3 && memcmp(path, "/ws", 3) == 0 && k) {
        if (vlen >= key_cap) return HTTP_BAD;
        memcpy(key, k, vlen);
        key[vlen] = 0;
        return HTTP_WS_UPGRADE;
    }
    if ((plen == 1 && path[0] == '/') ||
        (plen == 11 && memcmp(path, "/index.html", 11) == 0) ||
        (plen >= 2 && path[0] == '/' && path[1] == '?'))
        return HTTP_PAGE;
    return HTTP_NOT_FOUND;
}

ws_result_t ws_decode(uint8_t *buf, size_t len, uint8_t *opcode,
                      uint8_t **payload, size_t *plen, size_t *consumed) {
    if (len < 2) return WS_NEED_MORE;
    uint8_t op = buf[0] & 0x0F;
    // [fix] Fragmented messages are not supported (ours are a few bytes; browsers send them
    // whole). Refuse a first fragment (FIN clear) or a continuation instead of executing a part.
    if (!(buf[0] & 0x80) || op == 0 /* continuation */) return WS_ERROR;
    bool masked = (buf[1] & 0x80) != 0;
    size_t n = buf[1] & 0x7F;
    size_t hdr = 2;
    if (n == 126) {
        if (len < 4) return WS_NEED_MORE;
        n = (size_t)buf[2] << 8 | buf[3];
        hdr = 4;
    } else if (n == 127) {
        return WS_ERROR;                         // 64-bit length: our frames are never that large
    }
    if (masked) hdr += 4;
    if (len < hdr + n) return WS_NEED_MORE;

    uint8_t *p = buf + hdr;
    if (masked) {
        const uint8_t *m = buf + hdr - 4;
        for (size_t i = 0; i < n; i++) p[i] ^= m[i & 3];
    }
    *opcode = op;
    *payload = p;
    *plen = n;
    *consumed = hdr + n;
    return WS_FRAME;
}

size_t ws_encode(uint8_t opcode, const uint8_t *payload, size_t plen, uint8_t *out) {
    size_t o = 0;
    out[o++] = 0x80 | (opcode & 0x0F);           // FIN + opcode
    if (plen < 126) {
        out[o++] = (uint8_t)plen;
    } else {
        out[o++] = 126;
        out[o++] = (uint8_t)(plen >> 8);
        out[o++] = (uint8_t)plen;
    }
    memcpy(out + o, payload, plen);
    return o + plen;
}
