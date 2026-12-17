// lwipopts.h - lwIP configuration for FreeRTOS (pico_cyw43_arch_lwip_sys_freertos)
// If the project already has an lwipopts.h, keep it and make sure NO_SYS=0, LWIP_UDP=1,
// LWIP_TCP=1 and LWIP_TCPIP_CORE_LOCKING_INPUT=1.
#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H

#define NO_SYS                      0
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0
#define MEM_LIBC_MALLOC             0
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    24000   // the web server copies data when sending
#define MEMP_NUM_TCP_SEG            32
#define MEMP_NUM_ARP_QUEUE          10
#define MEMP_NUM_UDP_PCB            6
#define MEMP_NUM_TCP_PCB            8       // web server: up to 4 connections + TIME_WAIT
#define PBUF_POOL_SIZE              24
#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_ICMP                   1
#define LWIP_RAW                    1
#define LWIP_UDP                    1
#define LWIP_TCP                    1
#define TCP_MSS                     1460
#define TCP_WND                     (8 * TCP_MSS)
#define TCP_SND_BUF                 (8 * TCP_MSS)
#define TCP_SND_QUEUELEN            ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define LWIP_NETIF_STATUS_CALLBACK  1
#define LWIP_NETIF_LINK_CALLBACK    1
#define LWIP_NETIF_HOSTNAME         1
#define LWIP_NETIF_TX_SINGLE_PBUF   1
#define LWIP_IPV4                   1
#define LWIP_DHCP                   1
#define DHCP_DOES_ARP_CHECK         0
#define LWIP_DHCP_DOES_ACD_CHECK    0
#define LWIP_CHKSUM_ALGORITHM       3
#define LWIP_STATS                  0
#define LWIP_STATS_DISPLAY          0
#define LWIP_DEBUG                  0

// ---- FreeRTOS (NO_SYS=0) ----
#define TCPIP_THREAD_STACKSIZE      2048
// [perf] lwIP's default is 1, the lowest app priority (same as the console and the gimbal log),
// and the thread was created with no core affinity. Every web/UDP callback runs in it, so with
// the gimbal on core 0 the web page got slow. 3 = above comm (2), below safety and the CYW43
// driver (4). comm_task pins it to core 1 right after cyw43_arch_init().
#define TCPIP_THREAD_PRIO           3
#define DEFAULT_THREAD_STACKSIZE    1024
#define DEFAULT_RAW_RECVMBOX_SIZE   8
#define DEFAULT_UDP_RECVMBOX_SIZE   8
#define DEFAULT_TCP_RECVMBOX_SIZE   8
#define DEFAULT_ACCEPTMBOX_SIZE     8
#define TCPIP_MBOX_SIZE             8
#define LWIP_TIMEVAL_PRIVATE        0
#define LWIP_TCPIP_CORE_LOCKING_INPUT 1

// lwIP's FreeRTOS port (contrib/ports/freertos/sys_arch.c) still uses the old portTICK_RATE_MS,
// which newer FreeRTOS only defines with configENABLE_BACKWARD_COMPATIBILITY=1.
// Alias it here instead of editing FreeRTOSConfig.h. It expands at the point of use, where portTICK_PERIOD_MS exists.
#ifndef portTICK_RATE_MS
#define portTICK_RATE_MS portTICK_PERIOD_MS
#endif

#endif
