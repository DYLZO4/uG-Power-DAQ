/**
  ******************************************************************************
  * @file           : mx_lwip.h
  * @brief          : LwIP STM32 interface initialization.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_lwip_license.md file
  * in the same directory as the generated code.
  * If no mx_lwip_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

#ifndef MX_LWIP_H
#define MX_LWIP_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "lwip/err.h"
#include "lwip/netif.h"
#include "eth_interface_freertos.h"

#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported macros -----------------------------------------------------------*/
#define MX_LWIP_MAX_INTERFACE_NB                10   /**< Maximum number of network interfaces. */
#define MX_LWIP_DATA_WORKER_QUEUE_SIZE          20   /**< Size of the message queue. */
/* Local edit (was 1000): return ERR_MEM to lwIP immediately when the TX queue is full. Blocking
 * here could stall TCPIP for a second, and the data worker itself sends PTP frames through this
 * path, so with a timeout it could wait on its own queue. */
#define MX_LWIP_DATA_WORKER_QUEUE_TX_TIMEOUT_MS 0
#define MX_LWIP_DATA_WORKER_STACK_SIZE          8192 /**< Stack size in bytes for the data worker thread. */
#define MX_LWIP_DATA_WORKER_PRIORITY            18   /**< Data worker thread priority. Local edit, see lwipopts_user.h. */
#define MX_LWIP_LINK_MONITOR_PERIOD_MS          100  /**< Link monitoring period in milliseconds. */
#define MX_LWIP_LINK_MONITOR_STACK_SIZE         1024 /**< Stack size in bytes for the link monitor thread. */
#define MX_LWIP_LINK_MONITOR_PRIORITY           5    /**< Link monitor thread priority. Local edit, see lwipopts_user.h. */
#define MX_LWIP_MAX_ETH_TX_BUFFERS              5    /**< Maximum number of Ethernet TX buffers. */
#define MX_LWIP_ETH_GIGABIT_SUPPORT             0    /**< Disable gigabit support in ethernet interface. */

/* Exported variables --------------------------------------------------------*/
/* Exported functions --------------------------------------------------------*/

/**
 * @brief  Initialize the LwIP stack and Ethernet interface.
 * @return ERR_OK on success, error code otherwise.
 */
err_t mx_lwip_init(void);

/**
 * @brief  De-initialize the LwIP stack and Ethernet interface.
 * @return ERR_OK on success, error code otherwise.
 */
err_t mx_lwip_deinit(void);

/**
 * @brief  Get the context structure for Ethernet interface 1.
 * @return Pointer to the Ethernet interface context.
 */
lwip_eth_interface_netif_context_t *mx_lwip_get_interface_context_1(void);

/**
 * @brief  Initialize Ethernet interface 1 and configure the provided netif.
 * @param  p_netif Pointer to the LwIP network interface structure to initialize.
 * @return ERR_OK on success, error code otherwise.
 */
err_t mx_lwip_init_interface_1(struct netif *p_netif);

/**
 * @brief  De-initialize Ethernet interface 1 and clear its context.
 * @param  p_netif Pointer to the LwIP network interface structure to de-initialize.
 */
void mx_lwip_deinit_interface_1(struct netif *p_netif);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* MX_LWIP_H */
