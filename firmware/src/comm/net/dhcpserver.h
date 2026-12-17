// dhcpserver.h - minimal DHCP server for the car's access point; leases 192.168.4.16 .. 192.168.4.23
// Handles DISCOVER -> OFFER and REQUEST -> ACK only, which is all a phone or laptop needs.
#pragma once
#include <stdint.h>
#include "lwip/ip_addr.h"

#define DHCPS_BASE_IP  16
#define DHCPS_MAX_IP   8

typedef struct {
    uint8_t mac[6];
    uint8_t used;
} dhcp_server_lease_t;

typedef struct {
    ip_addr_t ip;      // the server's (car's) own address, e.g. 192.168.4.1
    ip_addr_t nm;      // netmask
    dhcp_server_lease_t lease[DHCPS_MAX_IP];
    struct udp_pcb *udp;
} dhcp_server_t;

// Call after cyw43_arch_enable_ap_mode()
void dhcp_server_init(dhcp_server_t *d, ip_addr_t *ip, ip_addr_t *nm);
