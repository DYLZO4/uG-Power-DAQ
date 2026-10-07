#include "mqtt_task.h"
#include "daq_task.h"
#include "main.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/tcpip.h"
#include "lwip/apps/mqtt.h"
#include "lwip/apps/mqtt_opts.h"
#include "node_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <stddef.h>
#include <string.h>

/* The MQTT task is the only consumer of the DAQ ready queue. It turns the stream of DAQ2 packets
 * (64 frames x 6 channels, ~470 packets/s) into what the historian ingests: once every
 * JSON_INTERVAL_MS, one 50 Hz cycle per channel in the burst JSON format on the six
 * microgrid/<node>/<voltage|current>/phase_<x> topics. Every packet is released straight away,
 * so the DAQ never runs out of slots. Optionally (MQTT_PUBLISH_DAQ2) the raw packets are also
 * published, on a topic outside microgrid/# so Telegraf's JSON parser never sees them. */

/* PTP (Power Profile) time is TAI; ts is published as Unix-epoch UTC.
 * TAI - UTC = 37 s since 2017-01-01. Fixed until Announce's currentUtcOffset is parsed. */
#define TAI_UTC_OFFSET_NS  (37ULL * 1000000000ULL)

/* JSON burst: SAMPLES_PER_MSG samples ~SAMPLE_PERIOD_NS apart, i.e. one 50 Hz cycle at ~1 kHz.
 * Samples are every Nth DAQ frame, N = round(SAMPLE_PERIOD_NS / frame period), so dt_ns is the
 * real spacing (998424 ns at 30048 frames/s), not exactly 1 ms. */
#define JSON_INTERVAL_MS   5000U
#define SAMPLE_PERIOD_NS   1000000ULL
#define SAMPLES_PER_MSG    20U
#define JSON_CHANNELS      6U        /* VA, VB, VC, IA, IB, IC: the first six DAQ columns */

/* Connection management: retry a connect at most once a second, give up on one after 10 s */
#define MQTT_CONNECT_BACKOFF_MS   1000U
#define MQTT_CONNECT_DEADLINE_MS  10000U

#ifndef MQTT_PUBLISH_DAQ2
#define MQTT_PUBLISH_DAQ2  0
#endif
#if MQTT_PUBLISH_DAQ2
_Static_assert(sizeof(daq_packet_t) + sizeof(TOPIC_DAQ2) + 16 < MQTT_OUTPUT_RINGBUF_SIZE,
               "MQTT output ring must fit a maximum DAQ2 packet and topic");
#endif

/* Topic order matches DAQ columns 0..5 */
static const char *const json_topics[JSON_CHANNELS] = {
    TOPIC_VOLTAGE_A, TOPIC_VOLTAGE_B, TOPIC_VOLTAGE_C,
    TOPIC_CURRENT_A, TOPIC_CURRENT_B, TOPIC_CURRENT_C,
};

mqtt_stats_t g_mqtt_stats;

static mqtt_client_t *client;
static bool connecting;
static TickType_t attempt_tick;

/* One cycle being collected across consecutive packets */
typedef struct {
    bool active;                 /* collecting (started on a packet with a valid timestamp) */
    uint64_t next_index;         /* DAQ frame index of the next sample to take */
    uint32_t step_frames;        /* frames between samples */
    uint32_t count;              /* samples taken so far */
    uint32_t epoch;              /* PTP epoch the timestamps belong to */
    uint64_t ts_tai_ns;          /* time of the first sample (column 0) */
    uint32_t dt_ns;
    uint32_t offset_ns[JSON_CHANNELS];
    bool synced;
    float v[JSON_CHANNELS][SAMPLES_PER_MSG];
} json_cycle_t;

static json_cycle_t cycle;

/* --- Payload building --- */

/* newlib-nano printf has no %llu or %f, so numbers are printed as 32-bit integer parts */
static int append_fixed2(char *buf, size_t buf_len, size_t pos, float value)
{
    if (pos >= buf_len) {
        return 0;
    }
    long x100 = (long)((value * 100.0f) + ((value < 0.0f) ? -0.5f : 0.5f));
    unsigned long abs_x100 = (unsigned long)((x100 < 0) ? -x100 : x100);
    return snprintf(&buf[pos], buf_len - pos, "%s%lu.%02lu",
                    (x100 < 0) ? "-" : "", abs_x100 / 100UL, abs_x100 % 100UL);
}

static int build_waveform_payload(char *buf, size_t buf_len, uint64_t ts_ns, bool synced,
                                  uint32_t dt_ns, const float *values, uint32_t count)
{
    unsigned long ts_sec = (unsigned long)(ts_ns / 1000000000ULL);
    unsigned long ts_sub = (unsigned long)(ts_ns % 1000000000ULL);
    size_t pos;

    if (ts_sec > 0UL) {
        pos = (size_t)snprintf(buf, buf_len, "{\"ts\":%lu%09lu", ts_sec, ts_sub);
    } else {
        pos = (size_t)snprintf(buf, buf_len, "{\"ts\":%lu", ts_sub);
    }
    /* sync as 0/1, not true/false: Telegraf's JSON parser drops booleans */
    pos += (size_t)snprintf(&buf[pos], buf_len - pos, ",\"sync\":%u,\"dt_ns\":%lu,\"v\":[",
                            synced ? 1U : 0U, (unsigned long)dt_ns);
    for (uint32_t k = 0; k < count; k++) {
        if (k > 0U) {
            pos += (size_t)snprintf(&buf[pos], buf_len - pos, ",");
        }
        pos += (size_t)append_fixed2(buf, buf_len, pos, values[k]);
    }
    pos += (size_t)snprintf(&buf[pos], buf_len - pos, "]}");

    return (pos < buf_len) ? (int)pos : -1;   /* -1: truncated */
}

/* --- MQTT callbacks (TCPIP core context: no LOCK_TCPIP_CORE, no printf per publish) --- */

static void mqtt_pub_request_cb(void *arg, err_t result)
{
    (void)arg;
    if (result != ERR_OK) {
        g_mqtt_stats.failures++;
    }
}

static void mqtt_connection_cb(mqtt_client_t *c, void *arg, mqtt_connection_status_t status)
{
    (void)arg;
    connecting = false;
    if (status == MQTT_CONNECT_ACCEPTED) {
        g_mqtt_stats.connections++;
        printf("MQTT connected\n");
        static const char online_msg[] = "{\"status\":\"online\"}";
        if (mqtt_publish(c, TOPIC_HEARTBEAT, online_msg, (u16_t)strlen(online_msg),
                         1 /* QoS 1 per doc */, 1 /* retain */, mqtt_pub_request_cb, NULL) != ERR_OK) {
            g_mqtt_stats.failures++;
        }
    } else {
        g_mqtt_stats.connect_failures++;
        printf("MQTT connection lost/refused: %d\n", status);
    }
}

/* --- Connection management --- */

/* Connects, reconnects after broker loss, and drops the session if the link goes down.
 * Returns whether the client is connected right now. */
static bool mqtt_service_connection(const struct mqtt_connect_client_info_t *ci, const ip_addr_t *broker)
{
    TickType_t now = xTaskGetTickCount();

    LOCK_TCPIP_CORE();
    if (client == NULL) {
        client = mqtt_client_new();
    }
    bool connected = (client != NULL) && mqtt_client_is_connected(client);
    bool link_up = netif_is_link_up(&gnetif);
    if ((client != NULL) && !link_up && (connecting || connected)) {
        mqtt_disconnect(client);
        connecting = false;
        connected = false;
    }
    if ((client != NULL) && connecting && ((now - attempt_tick) >= pdMS_TO_TICKS(MQTT_CONNECT_DEADLINE_MS))) {
        mqtt_disconnect(client);
        connecting = false;
        g_mqtt_stats.connect_failures++;
    }
    if ((client != NULL) && !connected && link_up && !connecting
        && ((now - attempt_tick) >= pdMS_TO_TICKS(MQTT_CONNECT_BACKOFF_MS))) {
        attempt_tick = now;
        connecting = (mqtt_client_connect(client, broker, BROKER_PORT, mqtt_connection_cb, NULL, ci) == ERR_OK);
        if (!connecting) {
            g_mqtt_stats.connect_failures++;
        }
    }
    UNLOCK_TCPIP_CORE();

    return connected;
}

/* --- JSON cycle collection --- */

static void json_publish_cycle(void)
{
    /* PTP time before lock counts from boot (< 37 s), so clamp rather than wrap */
    uint64_t ts_utc = (cycle.ts_tai_ns >= TAI_UTC_OFFSET_NS) ? (cycle.ts_tai_ns - TAI_UTC_OFFSET_NS) : 0U;

    for (uint32_t c = 0; c < JSON_CHANNELS; c++) {
        static char payload[320];
        /* Currents are sampled one ADC slot after voltages: each column carries its own offset */
        int len = build_waveform_payload(payload, sizeof(payload), ts_utc + cycle.offset_ns[c],
                                         cycle.synced, cycle.dt_ns, cycle.v[c], SAMPLES_PER_MSG);
        if (len < 0) {
            g_mqtt_stats.json_dropped++;
            continue;
        }
        LOCK_TCPIP_CORE();
        err_t err = mqtt_client_is_connected(client)
                  ? mqtt_publish(client, json_topics[c], payload, (u16_t)len, 0, 0, mqtt_pub_request_cb, NULL)
                  : ERR_CONN;
        UNLOCK_TCPIP_CORE();
        if (err == ERR_OK) {
            g_mqtt_stats.json_published++;
        } else {
            g_mqtt_stats.json_dropped++;
        }
    }
}

/* Takes this packet's share of the cycle being collected. A cycle starts on a packet whose
 * timestamp is valid (its time becomes ts) and restarts if frames go missing or PTP steps. */
static void json_collect(const daq_packet_t *p)
{
    uint64_t first = p->first_output_index;
    uint64_t end = first + p->frames;

    if (cycle.active && ((first > cycle.next_index) || (p->ptp_epoch != cycle.epoch))) {
        cycle.active = false;   /* gap (dropped packet) or clock step: start over */
    }
    if (!cycle.active) {
        if (((p->flags & DAQ_FLAG_TIME_VALID) == 0U) || (p->channels < JSON_CHANNELS)) {
            return;
        }
        uint32_t frame_ns = (uint32_t)(p->period_q32_ns >> 32);
        cycle.step_frames = (uint32_t)((SAMPLE_PERIOD_NS + (frame_ns / 2U)) / frame_ns);
        if (cycle.step_frames == 0U) {
            cycle.step_frames = 1U;
        }
        cycle.dt_ns = (uint32_t)(((uint64_t)cycle.step_frames * p->period_q32_ns) >> 32);
        cycle.next_index = first;
        cycle.count = 0;
        cycle.epoch = p->ptp_epoch;
        cycle.ts_tai_ns = p->first_time_ns;
        cycle.synced = (p->flags & DAQ_FLAG_PTP_LOCKED) != 0U;
        for (uint32_t c = 0; c < JSON_CHANNELS; c++) {
            cycle.offset_ns[c] = p->offset_ns[c];
        }
        cycle.active = true;
    }

    while ((cycle.next_index < end) && (cycle.count < SAMPLES_PER_MSG)) {
        const float *row = &p->values[(cycle.next_index - first) * p->channels];
        for (uint32_t c = 0; c < JSON_CHANNELS; c++) {
            cycle.v[c][cycle.count] = row[c];
        }
        cycle.count++;
        cycle.next_index += cycle.step_frames;
    }
}

/* --- Task --- */

/**
  * @brief Function implementing the MQTTTask thread.
  * @param pvParameters: A pointer to the parameters passed to the task.
  * @retval None
  */
void mqtt_task_run(void *pvParameters)
{
    (void) pvParameters;
    printf("MQTTTask started\n");

    /* MQTT connection info */
    struct mqtt_connect_client_info_t ci;
    memset(&ci, 0, sizeof(ci));
    ci.client_id   = MQTT_CLIENT_ID;
    ci.keep_alive  = 60;

    /* Last Will and Testament, published if node disconnects ungracefully */
    ci.will_topic  = TOPIC_HEARTBEAT;
    ci.will_msg    = "{\"status\":\"offline\"}";
    ci.will_qos    = 1;
    ci.will_retain = 1;

    ip_addr_t broker_ip;
    IP4_ADDR(&broker_ip, BROKER_IP_ADDR0, BROKER_IP_ADDR1, BROKER_IP_ADDR2, BROKER_IP_ADDR3);

    attempt_tick = xTaskGetTickCount() - pdMS_TO_TICKS(MQTT_CONNECT_BACKOFF_MS);
    TickType_t last_json = xTaskGetTickCount();
    bool want_cycle = false;

    for (;;) {
        bool connected = mqtt_service_connection(&ci, &broker_ip);

        if (connected && !want_cycle && ((xTaskGetTickCount() - last_json) >= pdMS_TO_TICKS(JSON_INTERVAL_MS))) {
            want_cycle = true;
            cycle.active = false;
        }

        daq_packet_t *p;
        if (xQueueReceive(g_daq_ready_queue, &p, pdMS_TO_TICKS(20)) != pdPASS) {
            continue;
        }

        if (want_cycle) {
            json_collect(p);
            if (cycle.active && (cycle.count == SAMPLES_PER_MSG)) {
                json_publish_cycle();
                want_cycle = false;
                last_json = xTaskGetTickCount();
            }
        }

#if MQTT_PUBLISH_DAQ2
        if (connected) {
            LOCK_TCPIP_CORE();
            err_t err = mqtt_client_is_connected(client)
                      ? mqtt_publish(client, TOPIC_DAQ2, p,
                                     (u16_t)(offsetof(daq_packet_t, values) + (p->frames * p->channels * sizeof(float))),
                                     0, 0, mqtt_pub_request_cb, NULL)
                      : ERR_CONN;
            UNLOCK_TCPIP_CORE();
            if (err == ERR_OK) {
                g_mqtt_stats.daq2_published++;
            } else {
                g_mqtt_stats.daq2_dropped++;   /* no retry: sampling never waits on the network */
            }
        }
#endif

        /* Values were copied (JSON cycle) or by lwIP into its output ring (DAQ2) */
        daq_packet_release(p);
    }
}
