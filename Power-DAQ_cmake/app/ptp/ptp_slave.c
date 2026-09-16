#include "ptp_slave.h"
#include "eth_interface_freertos.h"   /* for lwip_eth_interface_low_level_output */
#include "lwip/pbuf.h"
#include <string.h>
#include <stdlib.h>   /* rand() */
#include "ptp_servo.h"

static void ptp_delay_req_timer_cb(TimerHandle_t xTimer);
static void ptp_delay_resp_timeout_cb(TimerHandle_t xTimer);
static void ptp_slave_abandon_cycle(const char *reason);


ptp_slave_ctx_t g_ptp_slave;

void ptp_slave_init(struct netif *p_netif)
{
  if (g_ptp_slave.lock != NULL)
  {
    printf("PTP: ptp_slave_init() called again - ignoring re-init, keeping existing state\r\n");
    return;
  }

  memset(&g_ptp_slave, 0, sizeof(g_ptp_slave));
  g_ptp_slave.state = PTP_SLAVE_IDLE;
  g_ptp_slave.lock = xSemaphoreCreateMutex();
  g_ptp_slave.p_netif = p_netif;
  memcpy(g_ptp_slave.local_mac, p_netif->hwaddr, 6);
  ptp_clock_identity_from_mac(p_netif->hwaddr, &g_ptp_slave.local_identity.clock_identity);
  g_ptp_slave.local_identity.port_number = 1;  /* single-port device */

  printf("PTP: board MAC = %02X:%02X:%02X:%02X:%02X:%02X\r\n",
         g_ptp_slave.local_mac[0], g_ptp_slave.local_mac[1], g_ptp_slave.local_mac[2],
         g_ptp_slave.local_mac[3], g_ptp_slave.local_mac[4], g_ptp_slave.local_mac[5]);

  g_ptp_slave.delay_req_timer = xTimerCreate("ptpDelayReq", pdMS_TO_TICKS(1000), pdFALSE, NULL,
                                              ptp_delay_req_timer_cb);

  g_ptp_slave.delay_resp_timeout_timer = xTimerCreate("ptpDelayRespTO",
                                                       pdMS_TO_TICKS(PTP_DELAY_RESP_TIMEOUT_MS),
                                                       pdFALSE, NULL,
                                                       ptp_delay_resp_timeout_cb);
}

/* Resets state to IDLE and cancels the timeout timer, whatever triggered the abandonment.
 * Caller must already hold g_ptp_slave.lock. */
static void ptp_slave_abandon_cycle(const char *reason)
{
  xTimerStop(g_ptp_slave.delay_resp_timeout_timer, 0);
  g_ptp_slave.t3_valid = false;
  printf("PTP: abandoning cycle (seq=%u) - %s\r\n", g_ptp_slave.pending_delay_req_seq, reason);
  g_ptp_slave.state = PTP_SLAVE_IDLE;
}

static void ptp_delay_resp_timeout_cb(TimerHandle_t xTimer)
{
  (void)xTimer;
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  /* Only act if we're still actually waiting - a legitimate Delay_Resp may have arrived
   * and stopped this timer in the same tick window it was firing. */
  if (g_ptp_slave.state == PTP_SLAVE_WAIT_DELAY_RESP)
  {
    ptp_slave_abandon_cycle("Delay_Resp timeout");
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_sync(const ptp_header_t *hdr, const ptp_timestamp_t *origin_ts, ptp_timestamp_t t2)
{
  if (hdr->domain_number != PTP_SLAVE_DOMAIN)
  {
    return;  /* not our domain - ignore silently, don't touch state */
  }

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  /* A new Sync while still waiting on a Delay_Resp would otherwise silently abandon
   * the old cycle via overwrite below - make that explicit and cancel the now-stale
   * timeout so it doesn't fire later against the new cycle's state. */
  if (g_ptp_slave.state == PTP_SLAVE_WAIT_DELAY_RESP)
  {
    ptp_slave_abandon_cycle("new Sync arrived mid-cycle");
  }

  g_ptp_slave.sync_seq_id = hdr->sequence_id;
  g_ptp_slave.t2 = t2;
  g_ptp_slave.master_identity = hdr->source_port_identity;
  g_ptp_slave.domain_number = hdr->domain_number;

  if (hdr->flags & PTP_FLAG_TWO_STEP)
  {
    g_ptp_slave.state = PTP_SLAVE_WAIT_FOLLOWUP;
  }
  else
  {
    g_ptp_slave.t1 = *origin_ts;
    g_ptp_slave.state = PTP_SLAVE_SYNC_COMPLETE;
    ptp_slave_schedule_delay_req();
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_followup(const ptp_header_t *hdr, const ptp_timestamp_t *precise_origin_ts)
{
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.state == PTP_SLAVE_WAIT_FOLLOWUP) && (hdr->sequence_id == g_ptp_slave.sync_seq_id))
  {
    g_ptp_slave.t1 = *precise_origin_ts;
    g_ptp_slave.state = PTP_SLAVE_SYNC_COMPLETE;
    ptp_slave_schedule_delay_req();
  }
  /* else: stale/mismatched Follow_Up - drop silently */

  xSemaphoreGive(g_ptp_slave.lock);
}

static void ptp_delay_req_timer_cb(TimerHandle_t xTimer)
{
  (void)xTimer;
  eth_interface_post_ptp_delay_req();
}

void ptp_slave_schedule_delay_req(void)
{
  uint32_t window_ms = (1u << PTP_LOG_MIN_DELAY_REQ_INTERVAL) * 1000u;
  uint32_t delay_ms = (uint32_t)(rand() % window_ms);
  if (delay_ms == 0) { delay_ms = 1; }  /* xTimerChangePeriod requires a nonzero tick count */

  xTimerChangePeriod(g_ptp_slave.delay_req_timer, pdMS_TO_TICKS(delay_ms), 0);
  xTimerStart(g_ptp_slave.delay_req_timer, 0);
}

uint16_t ptp_build_delay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len)
{
  if (buf_len < PTP_DELAY_REQ_FRAME_LEN)
  {
    return 0;  /* caller bug - buffer too small; consider an assert here instead */
  }

  xSemaphoreTake(ctx->lock, portMAX_DELAY);
  uint16_t seq = ctx->delay_req_seq_id++;
  uint8_t domain = ctx->domain_number;
  ptp_port_identity_t local = ctx->local_identity;
  uint8_t src_mac[6];
  memcpy(src_mac, ctx->local_mac, 6);
  xSemaphoreGive(ctx->lock);

  /* Ethernet header */
  memcpy(&frame_buf[0], PTP_MULTICAST_MAC, 6);
  memcpy(&frame_buf[6], src_mac, 6);
  frame_buf[12] = PTP_ETHERTYPE_HIGH;
  frame_buf[13] = PTP_ETHERTYPE_LOW;

  /* PTP common header */
  ptp_header_t hdr = {0};
  hdr.message_type         = PTP_MSGTYPE_DELAY_REQ;
  hdr.version_ptp           = 2;
  hdr.message_length        = PTP_MSG_LEN_DELAY_REQ;
  hdr.domain_number         = domain;
  hdr.flags                 = 0;  /* Delay_Req is never two-step */
  hdr.sequence_id            = seq;
  hdr.control_field          = PTP_CTRL_DELAY_REQ;
  hdr.log_message_interval   = PTP_LOG_MSG_INTERVAL_UNUSED;
  hdr.source_port_identity   = local;

  ptp_write_header(&frame_buf[14], &hdr);

  /* Delay_Req body: originTimestamp, zeroed - slave doesn't populate this meaningfully */
  ptp_write_zero_timestamp(&frame_buf[14 + 34]);

  return seq;
}

err_t ptp_send_delay_req(void)
{
  uint8_t frame_buf[PTP_DELAY_REQ_FRAME_LEN];
  uint16_t seq = ptp_build_delay_req_frame(&g_ptp_slave, frame_buf, sizeof(frame_buf));
  printf("PTP: sending DELAY_REQ seq=%u\r\n", seq);

  struct pbuf *p = pbuf_alloc(PBUF_RAW, PTP_DELAY_REQ_FRAME_LEN, PBUF_RAM);
  if (p == NULL)
  {
    return ERR_MEM;
  }
  memcpy(p->payload, frame_buf, PTP_DELAY_REQ_FRAME_LEN);

  err_t err = lwip_eth_interface_low_level_output(g_ptp_slave.p_netif, p);
  pbuf_free(p);

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);
  g_ptp_slave.pending_delay_req_seq = seq;
  g_ptp_slave.t3_valid = false;
  g_ptp_slave.state = PTP_SLAVE_WAIT_DELAY_RESP;
  xTimerStart(g_ptp_slave.delay_resp_timeout_timer, 0);
  xSemaphoreGive(g_ptp_slave.lock);

  return err;
}

void ptp_slave_handle_delay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t3)
{
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.state == PTP_SLAVE_WAIT_DELAY_RESP) && (hdr->sequence_id == g_ptp_slave.pending_delay_req_seq))
  {
    g_ptp_slave.t3 = t3;
    g_ptp_slave.t3_valid = true;
    printf("PTP: t3 captured for seq=%u\r\n", hdr->sequence_id);
  }
  else
  {
    printf("PTP: TX completion for seq=%u ignored (state=%d pending_seq=%u)\r\n",
           hdr->sequence_id, g_ptp_slave.state, g_ptp_slave.pending_delay_req_seq);
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_delay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t4,
                                  const ptp_port_identity_t *requesting_identity)
{
  if (!ptp_port_identity_equal(requesting_identity, &g_ptp_slave.local_identity))
  {
    return;  /* addressed to a different slave on this domain - not ours */
  }

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.state == PTP_SLAVE_WAIT_DELAY_RESP) && (hdr->sequence_id == g_ptp_slave.pending_delay_req_seq))
  {
    xTimerStop(g_ptp_slave.delay_resp_timeout_timer, 0);

    if (!g_ptp_slave.t3_valid)
    {
      printf("PTP: Delay_Resp seq=%u arrived before t3 was captured - dropping this cycle\r\n", hdr->sequence_id);
      g_ptp_slave.state = PTP_SLAVE_IDLE;
    }
    else
    {
      g_ptp_slave.t4 = *t4;

      int64_t t1_ns = ptp_timestamp_to_ns(&g_ptp_slave.t1);
      int64_t t2_ns = ptp_timestamp_to_ns(&g_ptp_slave.t2);
      int64_t t3_ns = ptp_timestamp_to_ns(&g_ptp_slave.t3);
      int64_t t4_ns = ptp_timestamp_to_ns(&g_ptp_slave.t4);

      int64_t offset_ns = ((t2_ns - t1_ns) - (t4_ns - t3_ns)) / 2;
      int64_t delay_ns  = ((t2_ns - t1_ns) + (t4_ns - t3_ns)) / 2;

      ptp_print_signed_ns("PTP offset = ", offset_ns);
      ptp_print_signed_ns("PTP path_delay = ", delay_ns);

      ptp_servo_feed(offset_ns);

      g_ptp_slave.state = PTP_SLAVE_IDLE;
    }
  }
    else
    {
        printf("PTP: Delay_Resp seq=%u dropped (state=%d pending_seq=%u)\r\n",
            hdr->sequence_id, g_ptp_slave.state, g_ptp_slave.pending_delay_req_seq);
    }

  xSemaphoreGive(g_ptp_slave.lock);
}