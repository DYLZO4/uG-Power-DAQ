#ifndef PTP_ETH_HOOKS_H
#define PTP_ETH_HOOKS_H

#include <stdbool.h>
#include "lwip/pbuf.h"
#include "stm32_hal.h"

/* Dispatches PTP frames to the slave. Returns true if the frame was PTP, in which case
 * the caller frees first_pbuf instead of passing it to netif->input(). */
bool ptp_eth_try_handle_rx(struct pbuf *first_pbuf, hal_eth_rx_cb_pkt_data_t rx_pkt_data);

/* Captures the hardware TX timestamp of Delay_Req (t3) and Pdelay_Req (t1) frames */
void ptp_eth_handle_tx_complete(hal_eth_tx_cb_pkt_data_t tx_pkt_data);

#endif /* PTP_ETH_HOOKS_H */
