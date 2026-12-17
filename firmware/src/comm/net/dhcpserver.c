// dhcpserver.c - see dhcpserver.h
#include <string.h>
#include <stdbool.h>

#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/ip.h"

#include "dhcpserver.h"

#define PORT_DHCP_SERVER 67
#define PORT_DHCP_CLIENT 68

#define DHCP_DISCOVER 1
#define DHCP_OFFER    2
#define DHCP_REQUEST  3
#define DHCP_ACK      5
#define DHCP_NAK      6

#define OPT_SUBNET_MASK   1
#define OPT_ROUTER        3
#define OPT_DNS           6
#define OPT_REQUESTED_IP  50
#define OPT_LEASE_TIME    51
#define OPT_MSG_TYPE      53
#define OPT_SERVER_ID     54
#define OPT_END           255

#define DHCP_FIXED_LEN    240      // op..file + magic cookie
#define DHCP_OPT_OFFSET   240
#define LEASE_TIME_S      (24 * 60 * 60)

static const uint8_t MAGIC[4] = {99, 130, 83, 99};

// Find an option in the options area; returns a pointer to its length byte, or NULL
static const uint8_t *find_opt(const uint8_t *opt, size_t n, uint8_t code) {
    size_t i = 0;
    while (i < n) {
        uint8_t c = opt[i];
        if (c == OPT_END) break;
        if (c == 0) { i++; continue; }           // pad
        if (i + 1 >= n) break;
        uint8_t len = opt[i + 1];
        if (i + 2 + len > n) break;
        if (c == code) return &opt[i + 1];
        i += 2 + len;
    }
    return NULL;
}

static uint8_t *put_opt(uint8_t *p, uint8_t code, uint8_t len, const void *val) {
    *p++ = code;
    *p++ = len;
    memcpy(p, val, len);
    return p + len;
}

static int lease_for_mac(dhcp_server_t *d, const uint8_t *mac) {
    int free_slot = -1;
    for (int i = 0; i < DHCPS_MAX_IP; i++) {
        if (d->lease[i].used && memcmp(d->lease[i].mac, mac, 6) == 0) return i;
        if (!d->lease[i].used && free_slot < 0) free_slot = i;
    }
    if (free_slot < 0) free_slot = 0;            // table full: reuse the first slot (fine for a car)
    memcpy(d->lease[free_slot].mac, mac, 6);
    d->lease[free_slot].used = 1;
    return free_slot;
}

static void dhcp_recv(void *arg, struct udp_pcb *upcb, struct pbuf *p,
                      const ip_addr_t *src, u16_t port) {
    (void)upcb; (void)src; (void)port;
    dhcp_server_t *d = (dhcp_server_t *)arg;
    uint8_t msg[548];

    if (!p) return;
    size_t n = p->tot_len;
    if (n < DHCP_FIXED_LEN + 3 || n > sizeof(msg)) { pbuf_free(p); return; }
    pbuf_copy_partial(p, msg, (u16_t)n, 0);
    pbuf_free(p);

    if (msg[0] != 1 /* BOOTREQUEST */ || memcmp(&msg[236], MAGIC, 4) != 0) return;

    const uint8_t *t = find_opt(&msg[DHCP_OPT_OFFSET], n - DHCP_OPT_OFFSET, OPT_MSG_TYPE);
    if (!t || t[0] != 1) return;
    uint8_t type = t[1];

    const uint8_t *mac = &msg[28];               // chaddr
    int idx = lease_for_mac(d, mac);

    const uint8_t *sip = (const uint8_t *)&ip_2_ip4(&d->ip)->addr;   // network byte order
    uint8_t yiaddr[4] = {sip[0], sip[1], sip[2], (uint8_t)(DHCPS_BASE_IP + idx)};

    uint8_t reply_type;
    if (type == DHCP_DISCOVER) {
        reply_type = DHCP_OFFER;
    } else if (type == DHCP_REQUEST) {
        const uint8_t *req = find_opt(&msg[DHCP_OPT_OFFSET], n - DHCP_OPT_OFFSET, OPT_REQUESTED_IP);
        const uint8_t *want = (req && req[0] == 4) ? &req[1] : &msg[12];   // option 50 or ciaddr
        bool zero = !want[0] && !want[1] && !want[2] && !want[3];
        reply_type = (zero || memcmp(want, yiaddr, 4) == 0) ? DHCP_ACK : DHCP_NAK;
    } else {
        return;                                  // RELEASE / INFORM etc. are ignored
    }

    // Reuse the request's fixed header and turn it into the reply
    uint8_t out[DHCP_FIXED_LEN + 64];
    memcpy(out, msg, DHCP_FIXED_LEN);
    out[0] = 2;                                  // BOOTREPLY
    memset(&out[12], 0, 4);                      // ciaddr
    memcpy(&out[16], reply_type == DHCP_NAK ? (const uint8_t *)"\0\0\0\0" : yiaddr, 4);
    memcpy(&out[20], sip, 4);                    // siaddr
    memset(&out[24], 0, 4);                      // giaddr
    memset(&out[44], 0, 192);                    // sname + file

    uint8_t *o = &out[DHCP_OPT_OFFSET];
    uint8_t rt = reply_type;
    o = put_opt(o, OPT_MSG_TYPE, 1, &rt);
    o = put_opt(o, OPT_SERVER_ID, 4, sip);
    if (reply_type != DHCP_NAK) {
        uint8_t lt[4] = {LEASE_TIME_S >> 24, (LEASE_TIME_S >> 16) & 0xFF,
                         (LEASE_TIME_S >> 8) & 0xFF, LEASE_TIME_S & 0xFF};
        o = put_opt(o, OPT_SUBNET_MASK, 4, &ip_2_ip4(&d->nm)->addr);
        o = put_opt(o, OPT_ROUTER, 4, sip);
        o = put_opt(o, OPT_DNS, 4, sip);
        o = put_opt(o, OPT_LEASE_TIME, 4, lt);
    }
    *o++ = OPT_END;
    size_t len = (size_t)(o - out);

    struct pbuf *q = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
    if (!q) return;
    memcpy(q->payload, out, len);
    struct netif *nif = &cyw43_state.netif[CYW43_ITF_AP];
    udp_sendto_if(d->udp, q, IP_ADDR_BROADCAST, PORT_DHCP_CLIENT, nif);
    pbuf_free(q);
}

void dhcp_server_init(dhcp_server_t *d, ip_addr_t *ip, ip_addr_t *nm) {
    memset(d, 0, sizeof(*d));
    ip_addr_copy(d->ip, *ip);
    ip_addr_copy(d->nm, *nm);

    cyw43_arch_lwip_begin();
    d->udp = udp_new();
    if (d->udp) {
        ip_set_option(d->udp, SOF_BROADCAST);
        udp_bind(d->udp, IP_ANY_TYPE, PORT_DHCP_SERVER);
        udp_recv(d->udp, dhcp_recv, d);
    }
    cyw43_arch_lwip_end();
}
