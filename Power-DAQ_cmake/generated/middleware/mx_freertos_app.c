/**
  ******************************************************************************
  * @file           : mx_freertos_app.c
  * @brief          : FreeRTOS initialization
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_freertos_license.md file
  * in the same directory as the generated code.
  * If no mx_freertos_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "mx_freertos_app.h"
#include "main.h"
#include "mx_lwip.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/tcpip.h"
#include "lwip/apps/mqtt.h"
#include <stdio.h>
#include <string.h>      
#include "node_config.h"

/* Private define ------------------------------------------------------------*/
#define DAQTask_stack_size  512U
#define MQTTTask_stack_size  1024U

#define TOPIC_VOLTAGE    "microgrid/" NODE_ID "/voltage/phase_a"
#define TOPIC_CURRENT    "microgrid/" NODE_ID "/current/phase_a"
#define TOPIC_HEARTBEAT  "microgrid/" NODE_ID "/status/heartbeat"

/* Private typedef -----------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/*-------------------- Tasks definition --------------------------------------*/
/* Definitions for DAQTask */
static TaskHandle_t DAQTask_Handle;
/* Definitions for MQTTTask */
static TaskHandle_t MQTTTask_Handle;

/* Private functions prototype -----------------------------------------------*/
/* Tasks entry function ------------------------------------------------------*/
static void StartDAQTask(void *pvParameters);
static void StartMQTTTask(void *pvParameters);

static mqtt_client_t *client;


/* --- Payload building --- */
static int build_sample_payload(char *buf, size_t buf_len, uint64_t ts_ns, float value)
{
    return snprintf(buf, buf_len, "{\"ts\":%llu,\"v\":%.4f}",
                     (unsigned long long)ts_ns, (double)value);
}

static uint64_t get_timestamp_ns(void)
{
    /* TODO: replace with PTP hardware timestamp read */
    return (uint64_t)xTaskGetTickCount() * 1000000ULL;
}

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
        mqtt_publish(client, TOPIC_HEARTBEAT, "{\"status\":\"online\"}", 20,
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
  * @brief Initializes FreeRTOS kernel objects.
  * @param None
  * @retval int32_t Returns 0 on success, -1 on failure.
  */
int32_t app_synctasks_init (void)
{
  BaseType_t ret;

  /* DAQTask creation-------------------------------------*/
  ret = xTaskCreate(StartDAQTask, "DAQTask", DAQTask_stack_size,
                    (void*) NULL, 3, &DAQTask_Handle);

  if (ret != pdPASS)
  {
      return -1;
  }

  /* MQTTTask creation-------------------------------------*/
  ret = xTaskCreate(StartMQTTTask, "MQTTTask", MQTTTask_stack_size,
                    (void*) NULL, 0, &MQTTTask_Handle);

  if (ret != pdPASS)
  {
      return -1;
  }

  return 0;
}

/* Tasks entry function ------------------------------------------------------*/
/**
  * @brief Function implementing the DAQTask thread.
  * @param pvParameters: A pointer to the parameters passed to the task.
  * @retval None
  */
static void StartDAQTask(void *pvParameters)
{
  ( void ) pvParameters;

  for(;;)
  {
    /* Infinite loop executing DAQTask functionality. */
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

/**
  * @brief Function implementing the MQTTTask thread.
  * @param pvParameters: A pointer to the parameters passed to the task.
  * @retval None
  */
static void StartMQTTTask(void *pvParameters)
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

        /* Build JSON payload for this sample */
        char payload[64];
        int len = build_sample_payload(payload, sizeof(payload), get_timestamp_ns(), 231.45f);

        /* Publish telemetry if connected */
        if (mqtt_client_is_connected(client)) {
            LOCK_TCPIP_CORE();
            mqtt_publish(client, TOPIC_VOLTAGE, payload, (u16_t)len,
                         0, 0, mqtt_pub_request_cb, NULL);
            UNLOCK_TCPIP_CORE();
        }
    }
}

