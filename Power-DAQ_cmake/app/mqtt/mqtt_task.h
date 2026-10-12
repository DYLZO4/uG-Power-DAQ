#ifndef MQTT_TASK_H
#define MQTT_TASK_H

#include <stdint.h>

/* Wrapping counters. "published" = copied into lwIP's output ring, not delivered. */
typedef struct {
  volatile uint32_t connections;
  volatile uint32_t connect_failures;  /* failed/refused/timed-out connects and lost sessions */
  volatile uint32_t failures;          /* publish callbacks reporting an error */
  volatile uint32_t json_published;    /* one per channel per cycle */
  volatile uint32_t json_dropped;
  volatile uint32_t ptp_published;   /* one per servo update */
  volatile uint32_t daq2_published;    /* only with MQTT_PUBLISH_DAQ2 */
  volatile uint32_t daq2_dropped;
} mqtt_stats_t;

extern mqtt_stats_t g_mqtt_stats;

void mqtt_task_run(void *pvParameters);

#endif /* MQTT_TASK_H */
