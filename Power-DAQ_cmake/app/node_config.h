#ifndef NODE_CONFIG_H
#define NODE_CONFIG_H

#include "lwip/ip4_addr.h"

/* ---- Per-node identity: set by CMake (NODE_ID, NODE_IP_LAST); these are the defaults ---- */
#ifndef NODE_ID
#define NODE_ID           "node_01"
#endif

/* ---- Per-node input scaling: version set by CMake (NODE_SHIELD_VERSION) ----
 * NODE_VOLTAGE_SCALE / NODE_CURRENT_SCALE are the measured V or A per volt at the ADC pin, shared
 * by phases A, B, C and the neutral. The 24V and 240V versions use the values below; manual takes
 * them from CMake (NODE_VOLTAGE_SCALE, NODE_CURRENT_SCALE). */
#define NODE_SHIELD_24V    1
#define NODE_SHIELD_240V   2
#define NODE_SHIELD_MANUAL 3
#ifndef NODE_SHIELD_VERSION
#define NODE_SHIELD_VERSION NODE_SHIELD_240V
#endif

/* SELECT SHIELD VOLTAGE CONFIGURATION HERE */
#define NODE_SHIELD_VERSION NODE_SHIELD_24V

#if NODE_SHIELD_VERSION == NODE_SHIELD_24V
#define NODE_VOLTAGE_SCALE (30.0f)   /* V per V */
#define NODE_CURRENT_SCALE (2.020202f)  /* A per V */
#elif NODE_SHIELD_VERSION == NODE_SHIELD_240V
/* TODO: fill in the 240V version's scaling, then delete the #error */
#error "240V scaling not set yet: define NODE_VOLTAGE_SCALE and NODE_CURRENT_SCALE in node_config.h, or build with -DNODE_SHIELD_VERSION=24V or manual"
#elif NODE_SHIELD_VERSION == NODE_SHIELD_MANUAL
#if !defined(NODE_VOLTAGE_SCALE) || !defined(NODE_CURRENT_SCALE)
#error "Manual scaling needs NODE_VOLTAGE_SCALE and NODE_CURRENT_SCALE"
#endif
#else
#error "Unknown NODE_SHIELD_VERSION"
#endif

/* ---- Per-node static network config ---- */
#define NODE_IP_ADDR0      192
#define NODE_IP_ADDR1      168
#define NODE_IP_ADDR2      99
#ifndef NODE_IP_ADDR3
#define NODE_IP_ADDR3      50
#endif

/* Locally administered unicast MAC built from the node's IP: 02:00:<a>:<b>:<c>:<d>. Stable across
 * boots and unique wherever the IPs are. Replaces the generated UID-derived address, which
 * changed on every boot. */
#define NODE_MAC_ADDR { 0x02U, 0x00U, NODE_IP_ADDR0, NODE_IP_ADDR1, NODE_IP_ADDR2, NODE_IP_ADDR3 }

#define NODE_NETMASK_ADDR0 255
#define NODE_NETMASK_ADDR1 255
#define NODE_NETMASK_ADDR2 255
#define NODE_NETMASK_ADDR3 0

#define NODE_GW_ADDR0      192
#define NODE_GW_ADDR1      168
#define NODE_GW_ADDR2      99
#define NODE_GW_ADDR3      1

/* ---- Broker (same for every node) ---- */
#define BROKER_IP_ADDR0    192
#define BROKER_IP_ADDR1    168
#define BROKER_IP_ADDR2    99
#define BROKER_IP_ADDR3    1
#define BROKER_PORT        1883

/* ---- Derived, don't touch ---- */
#define MQTT_CLIENT_ID     "mqttc-" NODE_ID

#define TOPIC_VOLTAGE_A    "microgrid/" NODE_ID "/voltage/phase_a"
#define TOPIC_VOLTAGE_B    "microgrid/" NODE_ID "/voltage/phase_b"
#define TOPIC_VOLTAGE_C    "microgrid/" NODE_ID "/voltage/phase_c"
#define TOPIC_CURRENT_A    "microgrid/" NODE_ID "/current/phase_a"
#define TOPIC_CURRENT_B    "microgrid/" NODE_ID "/current/phase_b"
#define TOPIC_CURRENT_C    "microgrid/" NODE_ID "/current/phase_c"
/* One message per Sync: offset, path delay, frequency correction and lock state */
#define TOPIC_PTP_STATUS   "microgrid/" NODE_ID "/ptp_status/servo"
/* Retained, once per connection: the firmware version this node runs */
#define TOPIC_FIRMWARE     "microgrid/" NODE_ID "/status/firmware"
/* No longer published; only cleared on connect (see mqtt_connection_cb) */
#define TOPIC_LEGACY_HEARTBEAT "microgrid/" NODE_ID "/status/heartbeat"
/* Not published with MQTT_PUBLISH_DAQ2=OFF. Outside microgrid/#, where Telegraf expects JSON. */
#define TOPIC_DAQ2         "daq2/" NODE_ID "/samples"

#endif /* NODE_CONFIG_H */