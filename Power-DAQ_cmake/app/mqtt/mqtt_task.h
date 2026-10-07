#ifndef MQTT_TASK_H
#define MQTT_TASK_H

#include <stdint.h>

/* Wrapping counters for the DAQStats line. "published" means copied into lwIP's output ring,
 * not delivered to the broker. */
typedef struct {
  volatile uint32_t connections;       /* accepted broker connections */
  volatile uint32_t connect_failures;  /* failed/refused/timed-out connects and lost sessions */
  volatile uint32_t failures;          /* publish callbacks reporting an error */
  volatile uint32_t json_published;    /* JSON burst messages (one per channel per cycle) */
  volatile uint32_t json_dropped;      /* JSON messages not queued (ring full, disconnected) */
  volatile uint32_t daq2_published;    /* raw DAQ2 packets (only with MQTT_PUBLISH_DAQ2) */
  volatile uint32_t daq2_dropped;
} mqtt_stats_t;

extern mqtt_stats_t g_mqtt_stats;

/* Consumes the DAQ ready queue, publishes JSON cycles (and optionally DAQ2), reconnects */
void mqtt_task_run(void *pvParameters);

#endif /* MQTT_TASK_H */
