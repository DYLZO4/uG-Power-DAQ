#ifndef PTP_ETH_HOOKS_H
#define PTP_ETH_HOOKS_H

#include <stdbool.h>
#include "lwip/pbuf.h"
#include "stm32_hal.h"

/* Inspects a fully-reassembled RX frame for a PTP ethertype and, if it is one,
 * parses and dispatches it to the slave state machine.
 * Returns true if the frame was PTP (caller should free first_pbuf and stop,
 * i.e. not hand it to netif->input()); false if it wasn't (caller proceeds
 * with normal IP stack handling). */
bool ptp_eth_try_handle_rx(struct pbuf *first_pbuf, hal_eth_rx_cb_pkt_data_t rx_pkt_data);

/* Inspects a completed TX frame for our own Delay_Req and, if it is one,
 * captures t3 from the hardware TX timestamp. */
void ptp_eth_handle_tx_complete(hal_eth_tx_cb_pkt_data_t tx_pkt_data);

#endif /* PTP_ETH_HOOKS_H */
