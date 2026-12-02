/**
 * @file mqtt_task.h
 * @brief MQTT publisher task: waveform bursts, PTP servo status, firmware version and raw DAQ packets.
 */
#ifndef MQTT_TASK_H
#define MQTT_TASK_H

#include <stdint.h>

/**
 * @brief MQTT publishing counters.
 *
 * All counters wrap. "Published" means copied into lwIP's output ring, not delivered.
 */
typedef struct {
  volatile uint32_t connections;       /**< Accepted broker connections */
  volatile uint32_t connect_failures;  /**< Failed/refused/timed-out connects and lost sessions */
  volatile uint32_t failures;          /**< Publish callbacks reporting an error */
  volatile uint32_t json_published;    /**< One per channel per cycle */
  volatile uint32_t json_dropped;      /**< JSON payloads truncated or not accepted by the client */
  volatile uint32_t ptp_published;     /**< One per servo update */
  volatile uint32_t daq2_published;    /**< Only with MQTT_PUBLISH_DAQ2 */
  volatile uint32_t daq2_dropped;      /**< Raw DAQ packets not accepted by the client */
} mqtt_stats_t;

/** @brief The MQTT task's counters. */
extern mqtt_stats_t g_mqtt_stats;

/**
 * @brief Entry point of the MQTT task; never returns.
 *
 * Sole consumer of the DAQ ready queue. Keeps the broker connection up, publishes the PTP servo
 * status after every update, the firmware version once per connection, one 50 Hz cycle per
 * channel as JSON every JSON_INTERVAL_MS, and (with MQTT_PUBLISH_DAQ2) every raw DAQ packet.
 * Each packet is released as soon as it has been handled.
 *
 * @param pvParameters Unused.
 */
void mqtt_task_run(void *pvParameters);

#endif /* MQTT_TASK_H */
