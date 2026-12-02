/**
 * @file eth_stats.h
 * @brief Ethernet driver pipeline counters.
 */
#ifndef APP_ETH_STATS_H
#define APP_ETH_STATS_H
#include <stdint.h>
/**
 * @brief Ethernet driver counters (eth_interface_freertos.c).
 *
 * All counters wrap. Read over SWD or from the DAQStats line.
 */
typedef struct {
  volatile uint32_t queued;           /**< Frames accepted onto the TX queue */
  volatile uint32_t queue_full;       /**< TX queue full (or no RAM for a copy): ERR_MEM to lwIP */
  volatile uint32_t tx_errors;        /**< Submission failures and completions with errors */
  volatile uint32_t tx_busy_timeouts; /**< HAL_BUSY for over 20 ms */
  volatile uint32_t tx_completed;     /**< TX completions reported by the HAL */
  volatile uint32_t rx_drops;         /**< No pbuf, bad frame, or TCPIP mailbox full */
  volatile uint32_t queue_high_water; /**< Highest TX queue depth seen */
  volatile uint32_t hw_events;        /**< IRQ notifications (coalesced) */
  volatile uint32_t ptp_queue_drops;  /**< PTP send requests rejected by a full TX queue */
  volatile uint32_t tx_linearized;    /**< Chains over MX_LWIP_MAX_ETH_TX_BUFFERS sent as a copy */
} eth_pipeline_stats_t;
/** @brief The driver's counters; defined in eth_interface_freertos.c. */
extern eth_pipeline_stats_t g_eth_pipeline_stats;
#endif
