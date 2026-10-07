/** @file eth_stats.h
 * @brief Diagnostic observations of queue and descriptor ownership.
 * @defgroup ethernet_pipeline Ethernet handoff
 * @brief Nonblocking enqueue and bounded worker retries above Ethernet DMA.
 * @{
 */
#ifndef APP_ETH_STATS_H
#define APP_ETH_STATS_H
#include <stdint.h>
/** @brief Wrapping counters; volatile is not an atomic cross-task snapshot. */
typedef struct {
  volatile uint32_t queued;           /**< Accepted TX queue submissions. */
  volatile uint32_t queue_full;       /**< Enqueues rejected with ERR_MEM, reference rolled back. */
  volatile uint32_t tx_errors;        /**< Worker submission or completion errors. */
  volatile uint32_t tx_busy_timeouts; /**< HAL_BUSY retries exceeded 20 ms. */
  volatile uint32_t tx_completed;     /**< Last-descriptor callbacks including errors. */
  volatile uint32_t rx_drops;         /**< RX allocation, framing, HAL or TCPIP-input drops. */
  volatile uint32_t queue_high_water; /**< Observed TX queue peak. */
  volatile uint32_t hw_events;        /**< Hardware event callbacks, possibly coalesced. */
  volatile uint32_t ptp_queue_drops;  /**< Delay-request worker-message submissions rejected. */
  volatile uint32_t tx_linearized;    /**< Chains longer than MX_LWIP_MAX_ETH_TX_BUFFERS sent as a copy. */
} eth_pipeline_stats_t;
extern eth_pipeline_stats_t g_eth_pipeline_stats; /**< Debugger/UART counters; do not clear live. */
#endif
/** @} */
