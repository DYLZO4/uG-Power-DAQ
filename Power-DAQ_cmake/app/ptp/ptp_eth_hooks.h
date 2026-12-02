/**
 * @file ptp_eth_hooks.h
 * @brief Hooks from the Ethernet driver's RX and TX-complete paths into the PTP slave.
 */
#ifndef PTP_ETH_HOOKS_H
#define PTP_ETH_HOOKS_H

#include <stdbool.h>
#include "lwip/pbuf.h"
#include "stm32_hal.h"

/**
 * @brief Dispatches a received PTP frame to the slave.
 *
 * Accepts untagged frames and frames with a single 802.1Q tag. Sync, Follow_Up, Delay_Resp,
 * Pdelay_Resp, Pdelay_Resp_Follow_Up and Announce are handled; other PTP message types are
 * consumed and ignored.
 *
 * @param first_pbuf  First pbuf of the received frame; the Ethernet and PTP headers must be in it.
 * @param rx_pkt_data HAL RX data carrying the hardware RX timestamp.
 * @return True if the frame was PTP, in which case the caller frees @p first_pbuf instead of
 *         passing it to netif->input().
 */
bool ptp_eth_try_handle_rx(struct pbuf *first_pbuf, hal_eth_rx_cb_pkt_data_t rx_pkt_data);

/**
 * @brief Captures the hardware TX timestamp of Delay_Req (t3) and Pdelay_Req (t1) frames.
 *
 * Non-PTP frames are ignored.
 *
 * @param tx_pkt_data HAL TX-complete data: the sent pbuf, status and hardware TX timestamp.
 */
void ptp_eth_handle_tx_complete(hal_eth_tx_cb_pkt_data_t tx_pkt_data);

#endif /* PTP_ETH_HOOKS_H */
