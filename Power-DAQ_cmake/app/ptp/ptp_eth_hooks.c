/**
 * @file ptp_eth_hooks.c
 * @brief Parses PTP frames from the Ethernet driver and hands them to the slave; see ptp_eth_hooks.h.
 */
#include "ptp_eth_hooks.h"
#include "ptp_protocol.h"
#include "ptp_slave.h"
#include <stdio.h>

bool ptp_eth_try_handle_rx(struct pbuf *first_pbuf, hal_eth_rx_cb_pkt_data_t rx_pkt_data)
{
  uint8_t *eth_hdr = (uint8_t *)first_pbuf->payload;
  uint16_t type_off = 12;

  /* Skip a single 802.1Q tag (Power Profile masters and PTP switches send tagged event messages) */
  if ((first_pbuf->len >= 18) && (eth_hdr[12] == 0x81U) && (eth_hdr[13] == 0x00U))
  {
    type_off = 16;
  }

  if (!((first_pbuf->len >= type_off + 2U) && (eth_hdr[type_off] == PTP_ETHERTYPE_HIGH) &&
        (eth_hdr[type_off + 1U] == PTP_ETHERTYPE_LOW)))
  {
    return false;
  }

  const uint8_t *ptp_buf = eth_hdr + type_off + 2U;
  ptp_header_t hdr;
  ptp_parse_header(ptp_buf, &hdr);

  if (hdr.message_type == PTP_MSGTYPE_SYNC)
  {
    ptp_timestamp_t t2 = { .seconds = rx_pkt_data.timestamp_high, .nanoseconds = rx_pkt_data.timestamp_low };
    ptp_timestamp_t origin_ts = {0};  /* only valid for one-step */

    if (!(hdr.flags & PTP_FLAG_TWO_STEP))
    {
      ptp_parse_timestamp(&ptp_buf[34], &origin_ts);
    }
    ptp_slave_handle_sync(&hdr, &origin_ts, t2);
    PTP_TRACE("SYNC seq=%u two_step=%u\r\n", hdr.sequence_id, (hdr.flags & PTP_FLAG_TWO_STEP) ? 1 : 0);
  }
  else if (hdr.message_type == PTP_MSGTYPE_FOLLOW_UP)
  {
    ptp_timestamp_t t1;
    ptp_parse_timestamp(&ptp_buf[34], &t1);
    ptp_slave_handle_followup(&hdr, &t1);
    PTP_TRACE("FOLLOW_UP seq=%u\r\n", hdr.sequence_id);
  }
  else if (hdr.message_type == PTP_MSGTYPE_DELAY_RESP)
  {
    ptp_timestamp_t t4;
    ptp_parse_timestamp(&ptp_buf[34], &t4);

    ptp_port_identity_t requesting_identity;
    ptp_parse_port_identity(&ptp_buf[44], &requesting_identity);

    ptp_slave_handle_delay_resp(&hdr, &t4, &requesting_identity);
    PTP_TRACE("DELAY_RESP seq=%u\r\n", hdr.sequence_id);
  }
  else if (hdr.message_type == PTP_MSGTYPE_PDELAY_RESP)
  {
    ptp_timestamp_t t2;  /* requestReceiptTimestamp */
    ptp_parse_timestamp(&ptp_buf[34], &t2);

    ptp_port_identity_t requesting_identity;
    ptp_parse_port_identity(&ptp_buf[44], &requesting_identity);

    ptp_timestamp_t t4 = { .seconds = rx_pkt_data.timestamp_high, .nanoseconds = rx_pkt_data.timestamp_low };

    ptp_slave_handle_pdelay_resp(&hdr, &t2, t4, &requesting_identity, hdr.correction_ns);
    PTP_TRACE("PDELAY_RESP seq=%u\r\n", hdr.sequence_id);
  }
  else if (hdr.message_type == PTP_MSGTYPE_PDELAY_RESP_FOLLOW_UP)
  {
    ptp_timestamp_t t3;  /* responseOriginTimestamp */
    ptp_parse_timestamp(&ptp_buf[34], &t3);

    ptp_port_identity_t requesting_identity;
    ptp_parse_port_identity(&ptp_buf[44], &requesting_identity);

    ptp_slave_handle_pdelay_resp_followup(&hdr, &t3, &requesting_identity);
    PTP_TRACE("PDELAY_RESP_FOLLOW_UP seq=%u\r\n", hdr.sequence_id);
  }
  else if ((hdr.message_type == PTP_MSGTYPE_ANNOUNCE) && (first_pbuf->len >= type_off + 2U + 46U))
  {
    ptp_slave_handle_announce(&hdr, (int16_t)ptp_rd_u16(&ptp_buf[44]));
    PTP_TRACE("ANNOUNCE seq=%u\r\n", hdr.sequence_id);
  }

  return true;
}

void ptp_eth_handle_tx_complete(hal_eth_tx_cb_pkt_data_t tx_pkt_data)
{
  /* Only PTP frames request a TX timestamp, so check the EtherType before expecting TTSS */
  if (tx_pkt_data.p_data == NULL)
  {
    return;
  }

  struct pbuf *tx_pbuf = (struct pbuf *)tx_pkt_data.p_data;
  uint8_t *eth_hdr = (uint8_t *)tx_pbuf->payload;
  if ((tx_pbuf->len >= 14) && (eth_hdr[12] == PTP_ETHERTYPE_HIGH) && (eth_hdr[13] == PTP_ETHERTYPE_LOW))
  {
    if ((tx_pkt_data.status & HAL_ETH_TX_STATUS_TTSS) == 0UL)
    {
      printf("PTP: TX complete but no timestamp (status=0x%08lX)\r\n", tx_pkt_data.status);
      return;
    }
    PTP_TRACE("TX TS captured: sec=%lu ns=%lu\r\n", tx_pkt_data.timestamp_high, tx_pkt_data.timestamp_low);

    const uint8_t *ptp_buf = eth_hdr + 14;
    ptp_header_t hdr;
    ptp_parse_header(ptp_buf, &hdr);
    if (hdr.message_type == PTP_MSGTYPE_DELAY_REQ)
    {
      ptp_timestamp_t t3 = { .seconds = tx_pkt_data.timestamp_high, .nanoseconds = tx_pkt_data.timestamp_low };
      ptp_slave_handle_delay_req_tx(&hdr, t3);
    }
    else if (hdr.message_type == PTP_MSGTYPE_PDELAY_REQ)
    {
      ptp_timestamp_t t1 = { .seconds = tx_pkt_data.timestamp_high, .nanoseconds = tx_pkt_data.timestamp_low };
      ptp_slave_handle_pdelay_req_tx(&hdr, t1);
    }
  }
}
