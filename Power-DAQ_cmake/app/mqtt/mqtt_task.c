/**
 * @file mqtt_task.c
 * @brief MQTT publisher task; see mqtt_task.h.
 *
 * Sole consumer of the DAQ ready queue (~470 packets/s). Every JSON_INTERVAL_MS it publishes one
 * 50 Hz cycle per channel as burst JSON for the historian; every packet is released straight
 * away so the DAQ never runs out of slots.
 */
#include "mqtt_task.h"
#include "daq_task.h"
#include "main.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/tcpip.h"
#include "lwip/apps/mqtt.h"
#include "lwip/apps/mqtt_opts.h"
#include "node_config.h"
#include "ptp_servo.h"
#include "ptp_slave.h"
#include "eth_ptp.h"
#include "fw_version.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief TAI - UTC offset to subtract from PTP time, in ns.
 *
 * PTP (Power Profile) time is TAI; ts is published as Unix-epoch UTC, using the master's
 * announced TAI - UTC offset, or PTP_DEFAULT_UTC_OFFSET_S until it has announced one.
 *
 * @return The offset in ns.
 */
static int64_t utc_offset_ns(void)
{
    int16_t offset_s = PTP_DEFAULT_UTC_OFFSET_S;
    (void)ptp_slave_utc_offset(&offset_s);
    return (int64_t)offset_s * 1000000000LL;
}

/** @name JSON waveform bursts
 *  One 50 Hz cycle at ~1 kHz: every Nth frame, N = round(SAMPLE_PERIOD_NS / frame period), so
 *  dt_ns is the real spacing (998424 ns at 30048 frames/s), not exactly 1 ms.
 *  @{ */
#define JSON_INTERVAL_MS   5000U       /**< Time between bursts */
#define SAMPLE_PERIOD_NS   1000000ULL  /**< Target sample spacing within a burst */
#define SAMPLES_PER_MSG    20U         /**< Samples per burst: one 50 Hz cycle */
#define JSON_CHANNELS      6U          /**< VA..VC, IA..IC: the first six DAQ columns */
/** @} */

#define MQTT_CONNECT_BACKOFF_MS   1000U    /**< Minimum time between connect attempts */
#define MQTT_CONNECT_DEADLINE_MS  10000U   /**< Give up on a connect attempt after this long */

#ifndef MQTT_PUBLISH_DAQ2
/** @brief Publish every raw DAQ packet on TOPIC_DAQ2. Set from CMake. */
#define MQTT_PUBLISH_DAQ2  1
#endif
#if MQTT_PUBLISH_DAQ2
_Static_assert(sizeof(daq_packet_t) + sizeof(TOPIC_DAQ2) + 16 < MQTT_OUTPUT_RINGBUF_SIZE,
               "MQTT output ring must fit a maximum DAQ2 packet and topic");
#endif

/** @brief JSON topics; order matches DAQ columns 0..5. */
static const char *const json_topics[JSON_CHANNELS] = {
    TOPIC_VOLTAGE_A, TOPIC_VOLTAGE_B, TOPIC_VOLTAGE_C,
    TOPIC_CURRENT_A, TOPIC_CURRENT_B, TOPIC_CURRENT_C,
};

mqtt_stats_t g_mqtt_stats;

static mqtt_client_t *client;       /**< lwIP MQTT client, created on first use */
static bool connecting;             /**< A connect attempt is in flight */
static TickType_t attempt_tick;     /**< When the last connect attempt started */

/** @brief One cycle, collected across consecutive packets. */
typedef struct {
    bool active;                 /**< Collection in progress */
    uint64_t next_index;         /**< DAQ frame index of the next sample to take */
    uint32_t step_frames;        /**< Frames between samples taken */
    uint32_t count;              /**< Samples collected so far */
    uint32_t epoch;              /**< PTP epoch of ts_tai_ns */
    uint64_t ts_tai_ns;          /**< First sample, column 0 */
    uint32_t dt_ns;              /**< Real spacing between samples taken */
    uint32_t offset_ns[JSON_CHANNELS];  /**< Per-channel sampling offset from column 0 */
    bool synced;                 /**< DAQ_FLAG_PTP_LOCKED was set on the first packet */
    float v[JSON_CHANNELS][SAMPLES_PER_MSG];  /**< Collected values, per channel */
} json_cycle_t;

static json_cycle_t cycle;             /**< The cycle being collected */
static uint32_t ptp_status_seq;        /**< Last servo update published */
static uint32_t firmware_connection;   /**< g_mqtt_stats.connections when the version was last published */

/* --- Payload building --- */

/**
 * @brief Appends @p value with two decimals at buf[pos].
 *
 * newlib-nano printf has no %llu or %f, so numbers are printed as 32-bit integer parts.
 *
 * @param buf     Output buffer.
 * @param buf_len Size of @p buf.
 * @param pos     Write position.
 * @param value   Value to print, rounded to 0.01.
 * @return snprintf()'s result: characters that would have been written, or 0 if @p pos is past the end.
 */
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

/**
 * @brief Builds one channel's burst as {"ts":...,"sync":0|1,"dt_ns":...,"v":[...]}.
 * @param buf     Output buffer.
 * @param buf_len Size of @p buf.
 * @param ts_ns   Unix-epoch UTC time of the first value, ns.
 * @param synced  PTP was locked when the samples were taken.
 * @param dt_ns   Spacing between values.
 * @param values  Values to publish.
 * @param count   Number of values.
 * @return Payload length, or -1 if it didn't fit.
 */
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

/* --- MQTT callbacks (run in the TCPIP thread: don't take LOCK_TCPIP_CORE) --- */

/**
 * @brief Publish-complete callback: counts failures.
 * @param arg    Unused.
 * @param result Publish result.
 */
static void mqtt_pub_request_cb(void *arg, err_t result)
{
    (void)arg;
    if (result != ERR_OK) {
        g_mqtt_stats.failures++;
    }
}

/**
 * @brief Connection status callback.
 *
 * On accept, counts the connection and clears the retained legacy heartbeat; otherwise counts a
 * connect failure.
 *
 * @param c      The client.
 * @param arg    Unused.
 * @param status Connection result.
 */
static void mqtt_connection_cb(mqtt_client_t *c, void *arg, mqtt_connection_status_t status)
{
    (void)arg;
    connecting = false;
    if (status == MQTT_CONNECT_ACCEPTED) {
        g_mqtt_stats.connections++;
        printf("MQTT connected\n");
        /* Delete the retained status earlier firmware left on the old heartbeat topic (empty
         * retained publish). Remove once no broker holds one. */
        if (mqtt_publish(c, TOPIC_LEGACY_HEARTBEAT, "", 0, 1, 1 /* retain */, mqtt_pub_request_cb, NULL) != ERR_OK) {
            g_mqtt_stats.failures++;
        }
    } else {
        g_mqtt_stats.connect_failures++;
        printf("MQTT connection lost/refused: %d\n", status);
    }
}

/**
 * @brief Appends a signed 64-bit integer at buf[pos].
 *
 * newlib-nano printf has no %lld, and offsets before the first clock step can be ~1e18 ns.
 *
 * @param buf     Output buffer.
 * @param buf_len Size of @p buf.
 * @param pos     Write position.
 * @param value   Value to print.
 * @return Number of characters; if they don't fit nothing is written, and the caller detects
 *         truncation from pos.
 */
static int append_i64(char *buf, size_t buf_len, size_t pos, int64_t value)
{
    char digits[21];
    size_t n = 0;
    uint64_t u = (value < 0) ? (uint64_t)0 - (uint64_t)value : (uint64_t)value;
    do {
        digits[n++] = (char)('0' + (u % 10u));
        u /= 10u;
    } while (u != 0u);
    if (value < 0) {
        digits[n++] = '-';
    }
    if ((pos + n) >= buf_len) {
        return (int)n;   /* caller detects truncation from pos */
    }
    for (size_t i = 0; i < n; i++) {
        buf[pos + i] = digits[n - 1u - i];
    }
    buf[pos + n] = '\0';
    return (int)n;
}

/** @brief Publishes the servo's latest update once, as JSON on TOPIC_PTP_STATUS. */
static void ptp_status_publish(void)
{
    ptp_servo_status_t s;
    if (!ptp_servo_status(&s) || (s.seq == ptp_status_seq)) {
        return;
    }
    ptp_status_seq = s.seq;

    /* Same timescale handling as the waveform bursts; before lock the master time can be small */
    int16_t utc_offset_s = PTP_DEFAULT_UTC_OFFSET_S;
    bool announced = ptp_slave_utc_offset(&utc_offset_s);
    int64_t offset_ns = (int64_t)utc_offset_s * 1000000000LL;
    int64_t ts = (s.master_time_ns >= offset_ns) ? (s.master_time_ns - offset_ns) : 0;
    /* Worst case is ~200 bytes; each step checks for room so a short buffer drops, not overflows */
    static char payload[256];
    const size_t cap = sizeof(payload);
    size_t pos = 0;
    const char *keys[3] = {"{\"ts\":", ",\"offset_ns\":", ",\"path_delay_ns\":"};
    const int64_t vals[3] = {ts, s.offset_ns, s.path_delay_ns};
    for (unsigned i = 0; (i < 3u) && (pos < cap); i++) {
        pos += (size_t)snprintf(&payload[pos], cap - pos, "%s", keys[i]);
        if (pos < cap) {
            pos += (size_t)append_i64(payload, cap, pos, vals[i]);
        }
    }
    /* locked/stepped as 0/1: Telegraf's JSON parser drops booleans */
    if (pos < cap) {
        pos += (size_t)snprintf(&payload[pos], cap - pos,
                                ",\"freq_ppb\":%ld,\"state\":%u,\"locked\":%u,\"stepped\":%u"
                                ",\"utc_offset_s\":%d,\"utc_announced\":%u}",
                                (long)s.freq_ppb, (unsigned)s.state, s.locked ? 1U : 0U,
                                s.stepped ? 1U : 0U, (int)utc_offset_s, announced ? 1U : 0U);
    }
    if (pos >= sizeof(payload)) {
        g_mqtt_stats.json_dropped++;
        return;
    }
    LOCK_TCPIP_CORE();
    err_t err = mqtt_client_is_connected(client)
              ? mqtt_publish(client, TOPIC_PTP_STATUS, payload, (u16_t)pos, 0, 0, mqtt_pub_request_cb, NULL)
              : ERR_CONN;
    UNLOCK_TCPIP_CORE();
    if (err == ERR_OK) {
        g_mqtt_stats.ptp_published++;
    } else {
        g_mqtt_stats.json_dropped++;
    }
}

/**
 * @brief Publishes the firmware version once per connection, retained, on TOPIC_FIRMWARE.
 *
 * Lets any subscriber see what each node runs. Waits for the servo's first clock step so ts is
 * real time; Telegraf stores it as a string field (json_string_fields in the historian's
 * telegraf.conf).
 */
static void firmware_publish(void)
{
    uint32_t connection = g_mqtt_stats.connections;
    ptp_servo_status_t s;
    if ((connection == firmware_connection) || !ptp_servo_status(&s) || (s.state != PTP_SERVO_LOCKED)) {
        return;
    }
    uint32_t sec, ns;
    ptp_read_time(&sec, &ns);
    int64_t ts = ((int64_t)sec * 1000000000LL) + (int64_t)ns - utc_offset_ns();
    static char payload[96];
    const size_t cap = sizeof(payload);
    size_t pos = (size_t)snprintf(payload, cap, "{\"ts\":");
    if (pos < cap) {
        pos += (size_t)append_i64(payload, cap, pos, ts);
    }
    if (pos < cap) {
        pos += (size_t)snprintf(&payload[pos], cap - pos, ",\"firmware\":\"%s\"}", FW_VERSION);
    }
    if (pos >= cap) {
        return;
    }
    LOCK_TCPIP_CORE();
    err_t err = mqtt_client_is_connected(client)
              ? mqtt_publish(client, TOPIC_FIRMWARE, payload, (u16_t)pos, 1, 1 /* retain */, mqtt_pub_request_cb, NULL)
              : ERR_CONN;
    UNLOCK_TCPIP_CORE();
    if (err == ERR_OK) {
        firmware_connection = connection;
    }
}

/* --- Connection management --- */

/**
 * @brief Keeps the broker connection up.
 *
 * Connects (at most once a second, 10 s deadline), reconnects after broker loss, and drops the
 * session if the link goes down.
 *
 * @param ci     Client info for the connect.
 * @param broker Broker address.
 * @return Whether the client is connected now.
 */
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

/** @brief Publishes the collected cycle: one JSON burst per channel, timestamped in UTC. */
static void json_publish_cycle(void)
{
    /* PTP time before lock counts from boot (< 37 s), so clamp rather than wrap */
    uint64_t offset_ns = (uint64_t)utc_offset_ns();
    uint64_t ts_utc = (cycle.ts_tai_ns >= offset_ns) ? (cycle.ts_tai_ns - offset_ns) : 0U;

    for (uint32_t c = 0; c < JSON_CHANNELS; c++) {
        static char payload[320];
        /* Currents are sampled one ADC slot after voltages */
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

/**
 * @brief Takes this packet's samples for the cycle being collected.
 *
 * A cycle starts on a packet with a valid timestamp and restarts on a frame gap or PTP step.
 *
 * @param p DAQ packet.
 */
static void json_collect(const daq_packet_t *p)
{
    uint64_t first = p->first_output_index;
    uint64_t end = first + p->frames;

    if (cycle.active && ((first > cycle.next_index) || (p->ptp_epoch != cycle.epoch))) {
        cycle.active = false;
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

void mqtt_task_run(void *pvParameters)
{
    (void) pvParameters;
    printf("MQTTTask started\n");

    /* MQTT connection info */
    struct mqtt_connect_client_info_t ci;
    memset(&ci, 0, sizeof(ci));
    ci.client_id   = MQTT_CLIENT_ID;
    ci.keep_alive  = 60;

    ip_addr_t broker_ip;
    IP4_ADDR(&broker_ip, BROKER_IP_ADDR0, BROKER_IP_ADDR1, BROKER_IP_ADDR2, BROKER_IP_ADDR3);

    attempt_tick = xTaskGetTickCount() - pdMS_TO_TICKS(MQTT_CONNECT_BACKOFF_MS);
    TickType_t last_json = xTaskGetTickCount();
    bool want_cycle = false;

    for (;;) {
        bool connected = mqtt_service_connection(&ci, &broker_ip);
        if (connected) {
            ptp_status_publish();
            firmware_publish();
        }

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

        daq_packet_release(p);
    }
}
