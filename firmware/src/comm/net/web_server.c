// web_server.c - minimal HTTP + WebSocket server on the lwIP raw TCP API
//
// All tcp_* callbacks run in lwIP's tcpip thread. web_server_broadcast() is called from a
// normal task and takes the lwIP lock with cyw43_arch_lwip_begin/end.
#include <stdio.h>
#include <string.h>

#include "pico/cyw43_arch.h"
#include "lwip/tcp.h"

#include "web_server.h"
#include "web_proto.h"
#include "ws_crypto.h"
#include "web_page.h"          // generated from web/index.html: web_page[], web_page_len

#define WEB_PORT      80
#define MAX_CONNS     4
#define RX_BUF        1024

typedef struct {
    struct tcp_pcb *pcb;
    bool     used;
    bool     ws;               // upgraded to WebSocket
    bool     close_after;      // close once sent (plain HTTP response)
    uint16_t rx_len;
    uint8_t  rx[RX_BUF];
    const uint8_t *tx_ptr;     // part of the page not sent yet
    uint32_t tx_left;
} conn_t;

static conn_t       conns[MAX_CONNS];
static web_rx_cb_t  rx_cb;
static struct tcp_pcb *listen_pcb;

// ---------------------------------------------------------------------------
static void conn_free(conn_t *c) {
    memset(c, 0, sizeof(*c));
}

static void conn_close(conn_t *c) {
    if (c->pcb) {
        tcp_arg(c->pcb, NULL);
        tcp_recv(c->pcb, NULL);
        tcp_sent(c->pcb, NULL);
        tcp_err(c->pcb, NULL);
        tcp_poll(c->pcb, NULL, 0);
        if (tcp_close(c->pcb) != ERR_OK) tcp_abort(c->pcb);
    }
    conn_free(c);
}

static bool send_copy(conn_t *c, const void *data, size_t len) {
    if (tcp_sndbuf(c->pcb) < len) return false;
    if (tcp_write(c->pcb, data, (u16_t)len, TCP_WRITE_FLAG_COPY) != ERR_OK) return false;
    tcp_output(c->pcb);
    return true;
}

// Push as much of the remaining page as fits into the send buffer; the sent callback continues
static void pump(conn_t *c) {
    while (c->tx_left > 0) {
        u16_t room = tcp_sndbuf(c->pcb);
        if (room == 0) break;
        u16_t n = (c->tx_left > room) ? room : (u16_t)c->tx_left;
        if (n > 1024) n = 1024;                     // small chunks so one send does not hog pbufs
        if (tcp_write(c->pcb, c->tx_ptr, n, TCP_WRITE_FLAG_COPY) != ERR_OK) break;
        c->tx_ptr += n;
        c->tx_left -= n;
    }
    tcp_output(c->pcb);
}

static void send_ws_frame(conn_t *c, uint8_t op, const uint8_t *data, size_t len) {
    uint8_t buf[132];
    if (len > sizeof(buf) - 4) return;
    size_t n = ws_encode(op, data, len, buf);
    send_copy(c, buf, n);                           // buffer full: drop this frame (losing one status frame is fine)
}

// ---------------------------------------------------------------------------
static void handle_http(conn_t *c) {
    char key[64];
    size_t used = 0;
    http_req_t r = http_parse(c->rx, c->rx_len, key, sizeof(key), &used);
    if (r == HTTP_INCOMPLETE) {
        if (c->rx_len >= RX_BUF) conn_close(c);     // request header too long
        return;
    }

    if (r == HTTP_WS_UPGRADE) {
        char accept[29];
        ws_accept_key(key, strlen(key), accept);
        char resp[160];
        int n = snprintf(resp, sizeof(resp),
                         "HTTP/1.1 101 Switching Protocols\r\n"
                         "Upgrade: websocket\r\nConnection: Upgrade\r\n"
                         "Sec-WebSocket-Accept: %s\r\n\r\n", accept);
        send_copy(c, resp, (size_t)n);
        c->ws = true;
        // the first frame may follow the header directly; keep it
        memmove(c->rx, c->rx + used, c->rx_len - used);
        c->rx_len -= (uint16_t)used;
        printf("[web] websocket client connected (%d open)\n", web_server_clients());
        return;
    }

    if (r == HTTP_PAGE) {
        char hdr[160];
        int n = snprintf(hdr, sizeof(hdr),
                         "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                         "Content-Length: %u\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
                         (unsigned)web_page_len);
        send_copy(c, hdr, (size_t)n);
        c->tx_ptr = web_page;
        c->tx_left = web_page_len;
        c->close_after = true;
        c->rx_len = 0;
        pump(c);
        return;
    }

    static const char nf[] = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    send_copy(c, nf, sizeof(nf) - 1);
    c->close_after = true;
    c->rx_len = 0;
}

static void handle_ws(conn_t *c) {
    for (;;) {
        uint8_t op, *payload;
        size_t plen, used;
        ws_result_t r = ws_decode(c->rx, c->rx_len, &op, &payload, &plen, &used);
        if (r == WS_NEED_MORE) {
            if (c->rx_len >= RX_BUF) conn_close(c);
            return;
        }
        if (r == WS_ERROR) { conn_close(c); return; }

        if (op == WS_OP_BIN) {
            if (rx_cb) rx_cb(payload, plen);
        } else if (op == WS_OP_PING) {
            send_ws_frame(c, WS_OP_PONG, payload, plen);
        } else if (op == WS_OP_CLOSE) {
            send_ws_frame(c, WS_OP_CLOSE, NULL, 0);
            printf("[web] websocket client closed\n");
            conn_close(c);
            return;
        }
        memmove(c->rx, c->rx + used, c->rx_len - used);
        c->rx_len -= (uint16_t)used;
    }
}

// ---------------------------------------------------------------------------
static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    conn_t *c = (conn_t *)arg;
    if (!c) { if (p) pbuf_free(p); return ERR_OK; }
    if (!p || err != ERR_OK) {                      // peer closed the connection
        if (p) pbuf_free(p);
        if (c->ws) printf("[web] websocket client gone\n");
        conn_close(c);
        return ERR_OK;
    }

    u16_t n = p->tot_len;
    if (c->rx_len + n > RX_BUF) {
        pbuf_free(p);
        conn_close(c);
        return ERR_OK;
    }
    pbuf_copy_partial(p, c->rx + c->rx_len, n, 0);
    c->rx_len += n;
    tcp_recved(pcb, n);
    pbuf_free(p);

    if (c->ws) {
        handle_ws(c);
    } else {
        handle_http(c);
        if (c->used && c->ws && c->rx_len) handle_ws(c);   // first frame right after the handshake
    }
    return ERR_OK;
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t len) {
    (void)len;
    conn_t *c = (conn_t *)arg;
    if (!c) return ERR_OK;
    if (c->tx_left) pump(c);
    if (c->close_after && c->tx_left == 0 && tcp_sndqueuelen(pcb) == 0) conn_close(c);
    return ERR_OK;
}

static void on_err(void *arg, err_t err) {
    (void)err;
    conn_t *c = (conn_t *)arg;
    if (c) conn_free(c);                      
}

// Called every 2 s (4 x 500 ms): drop plain HTTP connections that got stuck
static err_t on_poll(void *arg, struct tcp_pcb *pcb) {
    (void)pcb;
    conn_t *c = (conn_t *)arg;
    if (c && !c->ws && c->tx_left == 0) conn_close(c);
    return ERR_OK;
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    (void)arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    conn_t *c = NULL;
    for (int i = 0; i < MAX_CONNS; i++)
        if (!conns[i].used) { c = &conns[i]; break; }
    if (!c) {                                       // no free slot
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    conn_free(c);
    c->used = true;
    c->pcb = pcb;
    tcp_arg(pcb, c);
    tcp_recv(pcb, on_recv);
    tcp_sent(pcb, on_sent);
    tcp_err(pcb, on_err);
    tcp_poll(pcb, on_poll, 4);
    tcp_nagle_disable(pcb);                         // send small packets immediately: lower control latency
    return ERR_OK;
}

// ---------------------------------------------------------------------------
void web_server_init(web_rx_cb_t on_rx) {
    rx_cb = on_rx;
    cyw43_arch_lwip_begin();
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    if (pcb && tcp_bind(pcb, IP_ANY_TYPE, WEB_PORT) == ERR_OK) {
        listen_pcb = tcp_listen_with_backlog(pcb, MAX_CONNS);
        tcp_accept(listen_pcb, on_accept);
        printf("[web] http://192.168.4.1 ready (%u bytes page)\n", (unsigned)web_page_len);
    } else {
        printf("[web] failed to start server\n");
    }
    cyw43_arch_lwip_end();
}

void web_server_broadcast(const uint8_t *data, size_t len) {
    cyw43_arch_lwip_begin();
    for (int i = 0; i < MAX_CONNS; i++)
        if (conns[i].used && conns[i].ws) send_ws_frame(&conns[i], WS_OP_BIN, data, len);
    cyw43_arch_lwip_end();
}

int web_server_clients(void) {
    int n = 0;
    for (int i = 0; i < MAX_CONNS; i++)
        if (conns[i].used && conns[i].ws) n++;
    return n;
}
