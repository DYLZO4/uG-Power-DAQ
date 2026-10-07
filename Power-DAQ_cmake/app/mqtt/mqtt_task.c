#include "mqtt_task.h"
#include "main.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/tcpip.h"
#include "lwip/apps/mqtt.h"
#include "node_config.h"
#include "eth_ptp.h"
#include "ptp_servo.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static mqtt_client_t *client;

/* --- Payload building --- */
/* PTP (Power Profile) time is TAI; ts is published as Unix-epoch UTC.
 * TAI - UTC = 37 s since 2017-01-01. Fixed until Announce's currentUtcOffset is parsed. */
#define TAI_UTC_OFFSET_S  37U

/* Simulated 3-phase waveform: one 50 Hz cycle per message, sampled at 1 kHz */
#define GRID_FREQ_HZ        50U
#define SAMPLE_PERIOD_NS    1000000ULL                              /* 1 kHz */
#define CYCLE_PERIOD_NS     (1000000000ULL / GRID_FREQ_HZ)          /* 20 ms */
#define SAMPLES_PER_MSG     (CYCLE_PERIOD_NS / SAMPLE_PERIOD_NS)    /* 20 */

#define PI_F  3.14159265f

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

/* Samples are generated from absolute PTP time, so synced nodes produce identical phase */
static int build_waveform_payload(char *buf, size_t buf_len, uint64_t ts_ns, bool synced,
                                  float amplitude_pk, float phase_deg)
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
                            synced ? 1U : 0U, (unsigned long)SAMPLE_PERIOD_NS);

    float phase_rad = phase_deg * (PI_F / 180.0f);
    for (uint32_t k = 0; k < SAMPLES_PER_MSG; k++) {
        uint64_t t_in_cycle = (ts_ns + (k * SAMPLE_PERIOD_NS)) % CYCLE_PERIOD_NS;
        float angle = (2.0f * PI_F * (float)t_in_cycle / (float)CYCLE_PERIOD_NS) + phase_rad;
        if (k > 0U) {
            pos += (size_t)snprintf(&buf[pos], buf_len - pos, ",");
        }
        pos += (size_t)append_fixed2(buf, buf_len, pos, amplitude_pk * sinf(angle));
    }
    pos += (size_t)snprintf(&buf[pos], buf_len - pos, "]}");

    return (pos < buf_len) ? (int)pos : -1;   /* -1: truncated */
}

/* UTC ns from the PTP hardware clock. Before lock the clock counts from boot, so ts is
 * only meaningful when ptp_is_synced() is true. */
static uint64_t get_timestamp_ns(void)
{
    uint32_t sec, ns;
    ptp_read_time(&sec, &ns);
    uint32_t utc_sec = (sec >= TAI_UTC_OFFSET_S) ? (sec - TAI_UTC_OFFSET_S) : 0U;
    return ((uint64_t)utc_sec * 1000000000ULL) + ns;
}

static bool ptp_is_synced(void)
{
    return g_ptp_servo.state == PTP_SERVO_LOCKED;
}

/* One MQTT topic per measured channel. Simulated until the ADC task exists:
 * 230 V rms / 12 A rms, ABC sequence, current lagging voltage by 30 deg (PF 0.87). */
typedef struct {
    const char *topic;
    float amplitude_pk;
    float phase_deg;
} mqtt_channel_t;

#define V_PK  325.27f   /* 230 V rms * sqrt(2) */
#define I_PK  16.97f    /* 12 A rms * sqrt(2) */

static const mqtt_channel_t channels[] = {
    { TOPIC_VOLTAGE_A, V_PK,    0.0f },
    { TOPIC_VOLTAGE_B, V_PK, -120.0f },
    { TOPIC_VOLTAGE_C, V_PK,  120.0f },
    { TOPIC_CURRENT_A, I_PK,  -30.0f },
    { TOPIC_CURRENT_B, I_PK, -150.0f },
    { TOPIC_CURRENT_C, I_PK,   90.0f },
};

/* --- MQTT callbacks --- */
static void mqtt_incoming_publish_cb(void *arg, const char *topic, u32_t tot_len)
{
    printf("Incoming publish on '%s', len %u\n", topic, (unsigned)tot_len);
}

static void mqtt_incoming_data_cb(void *arg, const u8_t *data, u16_t len, u8_t flags)
{
    printf("Payload: %.*s\n", len, data);
}

static void mqtt_sub_request_cb(void *arg, err_t result)
{
    printf("Subscribe result: %d\n", result);
}

static void mqtt_connection_cb(mqtt_client_t *client, void *arg, mqtt_connection_status_t status)
{
    if (status == MQTT_CONNECT_ACCEPTED) {
        printf("MQTT connected\n");
        mqtt_set_inpub_callback(client, mqtt_incoming_publish_cb, mqtt_incoming_data_cb, NULL);

        LOCK_TCPIP_CORE();
        static const char online_msg[] = "{\"status\":\"online\"}";
        mqtt_publish(client, TOPIC_HEARTBEAT, online_msg, (u16_t)strlen(online_msg),
                     1 /* QoS 1 per doc */, 1 /* retain */, NULL, NULL);
        UNLOCK_TCPIP_CORE();
    } else {
        printf("MQTT connect failed: %d\n", status);
    }
}

static void mqtt_pub_request_cb(void *arg, err_t result)
{
    printf("Publish result: %d\n", result);
}

/**
  * @brief Function implementing the MQTTTask thread.
  * @param pvParameters: A pointer to the parameters passed to the task.
  * @retval None
  */
void mqtt_task_run(void *pvParameters)
{
    (void) pvParameters;
    printf("MQTTTask started\n");

    /* Wait for Ethernet link before attempting to connect */
    while (!netif_is_link_up(&gnetif)) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    printf("Link up, connecting MQTT...\n");
    vTaskDelay(pdMS_TO_TICKS(200));

    client = mqtt_client_new();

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

    /* lwIP calls must be locked when made outside the tcpip thread */
    LOCK_TCPIP_CORE();
    mqtt_client_connect(client, &broker_ip, BROKER_PORT, mqtt_connection_cb, NULL, &ci);
    UNLOCK_TCPIP_CORE();

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));

        /* All channels share one timestamp: they represent the same sampling instant */
        uint64_t ts_ns = get_timestamp_ns();
        bool synced = ptp_is_synced();

        if (!mqtt_client_is_connected(client)) {
            continue;
        }

        for (size_t i = 0; i < sizeof(channels) / sizeof(channels[0]); i++) {
            static char payload[320];
            int len = build_waveform_payload(payload, sizeof(payload), ts_ns, synced,
                                             channels[i].amplitude_pk, channels[i].phase_deg);
            if (len < 0) {
                printf("Payload for %s truncated - skipping\n", channels[i].topic);
                continue;
            }
            printf("Publishing %s %s\n", channels[i].topic, payload);

            LOCK_TCPIP_CORE();
            err_t err = mqtt_publish(client, channels[i].topic, payload, (u16_t)len,
                                     0, 0, mqtt_pub_request_cb, NULL);
            UNLOCK_TCPIP_CORE();
            if (err != ERR_OK) {
                printf("Publish to %s failed to queue: %d\n", channels[i].topic, err);
            }
        }
    }
}
