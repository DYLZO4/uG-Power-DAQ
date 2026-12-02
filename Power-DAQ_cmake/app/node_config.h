/**
 * @file node_config.h
 * @brief Per-node build-time configuration: identity, input scaling, network, broker and MQTT topics.
 *
 * Most values can be overridden from CMake; the defaults here are used otherwise. Everything under
 * "Derived" is built from the node ID and shouldn't be edited directly.
 */
#ifndef NODE_CONFIG_H
#define NODE_CONFIG_H

#include "lwip/ip4_addr.h"

/** @name Node identity
 *  Set by CMake (NODE_ID, NODE_IP_LAST); these are the defaults.
 *  @{ */
#ifndef NODE_ID
/** @brief Node name, used in the MQTT client ID and every topic. */
#define NODE_ID           "node_01"
#endif
/** @} */

/** @name Input scaling
 *  Shield version set by CMake (NODE_SHIELD_VERSION).
 *
 *  NODE_VOLTAGE_SCALE / NODE_CURRENT_SCALE are the measured V or A per volt at the ADC pin, shared
 *  by phases A, B, C and the neutral. The 24V and 240V versions use the values below; manual takes
 *  them from CMake (NODE_VOLTAGE_SCALE, NODE_CURRENT_SCALE).
 *  @{ */
#define NODE_SHIELD_24V    1   /**< 24 V shield, scaling defined below */
#define NODE_SHIELD_240V   2   /**< 240 V shield, scaling defined below */
#define NODE_SHIELD_MANUAL 3   /**< Scaling supplied by CMake */
#ifndef NODE_SHIELD_VERSION
/** @brief Which shield this node is built for: one of NODE_SHIELD_24V, NODE_SHIELD_240V, NODE_SHIELD_MANUAL. */
#define NODE_SHIELD_VERSION NODE_SHIELD_240V
#endif

/**
 * @brief SELECT SHIELD VOLTAGE CONFIGURATION HERE.
 *
 * Overrides the default above and any NODE_SHIELD_VERSION passed from CMake.
 */
#define NODE_SHIELD_VERSION NODE_SHIELD_24V

#if NODE_SHIELD_VERSION == NODE_SHIELD_24V
#define NODE_VOLTAGE_SCALE (30.0f)      /**< V per V at the ADC pin */
#define NODE_CURRENT_SCALE (2.020202f)  /**< A per V at the ADC pin */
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
/** @} */

/** @name Static network config
 *  Per-node IPv4 address, netmask and gateway. Only the last address octet is set per node.
 *  @{ */
#define NODE_IP_ADDR0      192   /**< IP address, octet 0 */
#define NODE_IP_ADDR1      168   /**< IP address, octet 1 */
#define NODE_IP_ADDR2      99    /**< IP address, octet 2 */
#ifndef NODE_IP_ADDR3
#define NODE_IP_ADDR3      50    /**< IP address, octet 3; set per node by CMake */
#endif

/**
 * @brief Locally administered unicast MAC built from the node's IP: 02:00 followed by the four IP octets.
 *
 * Stable across boots and unique wherever the IPs are. Replaces the generated UID-derived address,
 * which changed on every boot.
 */
#define NODE_MAC_ADDR { 0x02U, 0x00U, NODE_IP_ADDR0, NODE_IP_ADDR1, NODE_IP_ADDR2, NODE_IP_ADDR3 }

#define NODE_NETMASK_ADDR0 255   /**< Netmask, octet 0 */
#define NODE_NETMASK_ADDR1 255   /**< Netmask, octet 1 */
#define NODE_NETMASK_ADDR2 255   /**< Netmask, octet 2 */
#define NODE_NETMASK_ADDR3 0     /**< Netmask, octet 3 */

#define NODE_GW_ADDR0      192   /**< Gateway, octet 0 */
#define NODE_GW_ADDR1      168   /**< Gateway, octet 1 */
#define NODE_GW_ADDR2      99    /**< Gateway, octet 2 */
#define NODE_GW_ADDR3      1     /**< Gateway, octet 3 */
/** @} */

/** @name MQTT broker
 *  Same for every node.
 *  @{ */
#define BROKER_IP_ADDR0    192   /**< Broker IP, octet 0 */
#define BROKER_IP_ADDR1    168   /**< Broker IP, octet 1 */
#define BROKER_IP_ADDR2    99    /**< Broker IP, octet 2 */
#define BROKER_IP_ADDR3    1     /**< Broker IP, octet 3 */
#define BROKER_PORT        1883  /**< Broker TCP port */
/** @} */

/** @name Derived values
 *  Built from NODE_ID; don't touch.
 *  @{ */
#define MQTT_CLIENT_ID     "mqttc-" NODE_ID   /**< MQTT client identifier */

#define TOPIC_VOLTAGE_A    "microgrid/" NODE_ID "/voltage/phase_a"   /**< Phase A voltage bursts (JSON) */
#define TOPIC_VOLTAGE_B    "microgrid/" NODE_ID "/voltage/phase_b"   /**< Phase B voltage bursts (JSON) */
#define TOPIC_VOLTAGE_C    "microgrid/" NODE_ID "/voltage/phase_c"   /**< Phase C voltage bursts (JSON) */
#define TOPIC_CURRENT_A    "microgrid/" NODE_ID "/current/phase_a"   /**< Phase A current bursts (JSON) */
#define TOPIC_CURRENT_B    "microgrid/" NODE_ID "/current/phase_b"   /**< Phase B current bursts (JSON) */
#define TOPIC_CURRENT_C    "microgrid/" NODE_ID "/current/phase_c"   /**< Phase C current bursts (JSON) */
/** @brief One message per Sync: offset, path delay, frequency correction and lock state. */
#define TOPIC_PTP_STATUS   "microgrid/" NODE_ID "/ptp_status/servo"
/** @brief Retained, once per connection: the firmware version this node runs. */
#define TOPIC_FIRMWARE     "microgrid/" NODE_ID "/status/firmware"
/** @brief No longer published; only cleared on connect (see mqtt_connection_cb()). */
#define TOPIC_LEGACY_HEARTBEAT "microgrid/" NODE_ID "/status/heartbeat"
/** @brief Raw DAQ packets. Not published with MQTT_PUBLISH_DAQ2=OFF. Outside microgrid/#, where Telegraf expects JSON. */
#define TOPIC_DAQ2         "daq2/" NODE_ID "/samples"
/** @} */

#endif /* NODE_CONFIG_H */
