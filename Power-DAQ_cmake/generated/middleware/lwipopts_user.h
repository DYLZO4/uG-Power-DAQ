/**
  ******************************************************************************
  * @file  lwipopts_user.h
  * @brief User overrides for LwIP options
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_lwip_license.md file
  * in the same directory as the generated code.
  * If no mx_lwip_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

#ifndef LWIPOPTS_USER_H
#define LWIPOPTS_USER_H

/*
 * Define here any LwIP option that should override the defaults from lwipopts.h.
 * This file is generated once as a configuration file and can then be customized.
 */

/* Example:
#define MEM_SIZE 32768
*/

/* Task priorities (higher number = higher priority), set together with mx_lwip.h,
 * mx_freertos_app.c and FreeRTOSConfig.h:
 *   DAQ 26 > ETH data worker 18 > TCPIP 17 > timer service 10 > MQTT 8 > link monitor 5.
 * Sampling must preempt networking; PTP timestamps are taken in hardware, so the extra
 * scheduling latency on PTP messages doesn't affect accuracy. */
#undef TCPIP_THREAD_PRIO
#define TCPIP_THREAD_PRIO 17

/* Buffering for streaming samples over MQTT. A binary sample packet is up to ~4.2 KB, so the
 * MQTT output ring holds one plus framing, and TCP can keep ~12 full segments in flight before
 * lwIP pushes back. These are capacities, not a delivery guarantee: when they fill, MQTT
 * publishes fail and the caller drops data rather than blocking.
 * MQTT_* were CMake -D defines (2048 / 8); moved here with the rest. */
#define MQTT_OUTPUT_RINGBUF_SIZE 8192
#define MQTT_REQ_MAX_IN_FLIGHT   16
#undef MEM_SIZE
#define MEM_SIZE                 32768             /* was 16384; TCP_SND_BUF comes out of this */
#undef TCP_SND_BUF
#define TCP_SND_BUF              (12 * TCP_MSS)    /* was 4 * MSS */
#undef TCP_SND_QUEUELEN
#define TCP_SND_QUEUELEN         48
#undef MEMP_NUM_TCP_SEG
#define MEMP_NUM_TCP_SEG         64                /* >= TCP_SND_QUEUELEN */
//Enable statistics collection in LwIP for debugging and performance analysis
#define LWIP_STATS       1
#define LWIP_STATS_DISPLAY 1
#define ICMP_STATS       1
#define IP_STATS         1
#define LINK_STATS       1

// Disable Checksum generation and checking in LwIP, since the hardware is doing it
#define CHECKSUM_CHECK_ICMP    0
#define CHECKSUM_GEN_ICMP      0
#define CHECKSUM_CHECK_IP      0   // only if you confirm hardware IP checksum offload is on
#define CHECKSUM_GEN_TCP       0   // when you get to TCP/MQTT later
#define CHECKSUM_CHECK_TCP     0

//Enable ARP queueing to allow multiple packets to be queued for transmission while waiting for ARP resolution
#define ARP_QUEUEING 1

#define PBUF_POOL_BUFSIZE 1536

#define LWIP_MQTT 1

#undef MEMP_NUM_TCPIP_MSG_INPKT
#define MEMP_NUM_TCPIP_MSG_INPKT   24   // >= TCPIP_MBOX_SIZE

#undef PBUF_POOL_SIZE
#define PBUF_POOL_SIZE   32

#endif /* LWIPOPTS_USER_H */
