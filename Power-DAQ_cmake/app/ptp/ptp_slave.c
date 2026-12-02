/**
 * @file ptp_slave.c
 * @brief PTP slave state machines for Sync, E2E delay and peer delay; see ptp_slave.h.
 *
 * Handlers run from the Ethernet driver's RX/TX paths and the timer task; all state in
 * g_ptp_slave is guarded by g_ptp_slave.lock, except announce_word.
 */
#include "ptp_slave.h"
#include "eth_interface_freertos.h"   /* for lwip_eth_interface_low_level_output */
#include "lwip/pbuf.h"
#include <string.h>
#include <stdlib.h>   /* rand() */
#include "ptp_servo.h"
#include "eth_ptp.h"   /* for ptp_print_time_of_day */

static void ptp_delay_req_timer_cb(TimerHandle_t xTimer);
static void ptp_delay_resp_timeout_cb(TimerHandle_t xTimer);
static void ptp_slave_abandon_cycle(const char *reason);

static void ptp_pdelay_req_timer_cb(TimerHandle_t xTimer);
static void ptp_pdelay_resp_timeout_cb(TimerHandle_t xTimer);
static void ptp_slave_abandon_pdelay_cycle(const char *reason);
static void ptp_slave_pdelay_finalize(void);
static void ptp_slave_p2p_try_offset(void);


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

  g_ptp_slave.pdelay_req_timer = xTimerCreate("ptpPdelayReq",
                                               pdMS_TO_TICKS(PTP_PDELAY_REQ_INTERVAL_MS),
                                               pdTRUE, NULL,
                                               ptp_pdelay_req_timer_cb);

  g_ptp_slave.pdelay_resp_timeout_timer = xTimerCreate("ptpPdelayRespTO",
                                                        pdMS_TO_TICKS(PTP_PDELAY_RESP_TIMEOUT_MS),
                                                        pdFALSE, NULL,
                                                        ptp_pdelay_resp_timeout_cb);
}

/**
 * @brief Abandons the E2E delay cycle in progress and returns to idle. Caller must hold g_ptp_slave.lock.
 * @param reason Logged with the abandoned sequence ID.
 */
static void ptp_slave_abandon_cycle(const char *reason)
{
  xTimerStop(g_ptp_slave.delay_resp_timeout_timer, 0);
  g_ptp_slave.t3_valid = false;
  printf("PTP: abandoning cycle (seq=%u) - %s\r\n", g_ptp_slave.pending_delay_req_seq, reason);
  g_ptp_slave.state = PTP_SLAVE_IDLE;
}

/**
 * @brief Delay_Resp timeout: abandons the cycle if still waiting.
 * @param xTimer Unused.
 */
static void ptp_delay_resp_timeout_cb(TimerHandle_t xTimer)
{
  (void)xTimer;
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  /* Delay_Resp may have arrived in the same tick the timer fired */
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
    return;
  }

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  /* Cancel the pending cycle so its timeout doesn't fire against the new one */
  if (g_ptp_slave.state == PTP_SLAVE_WAIT_DELAY_RESP)
  {
    ptp_slave_abandon_cycle("new Sync arrived mid-cycle");
  }

  g_ptp_slave.sync_seq_id = hdr->sequence_id;
  g_ptp_slave.t2 = t2;
  g_ptp_slave.sync_correction_ns = hdr->correction_ns;
  if (!ptp_port_identity_equal(&hdr->source_port_identity, &g_ptp_slave.master_identity))
  {
    /* A new master's timescale is unknown until it announces */
    g_ptp_slave.announce_word = 0;
  }
  g_ptp_slave.master_identity = hdr->source_port_identity;
  g_ptp_slave.domain_number = hdr->domain_number;

  /* Runs regardless of PTP_ACTIVE_DELAY_MECHANISM; no-op once started */
  ptp_slave_start_pdelay_cycle();

  if (hdr->flags & PTP_FLAG_TWO_STEP)
  {
    g_ptp_slave.state = PTP_SLAVE_WAIT_FOLLOWUP;
  }
  else
  {
    g_ptp_slave.t1 = *origin_ts;
    g_ptp_slave.state = PTP_SLAVE_SYNC_COMPLETE;
#if PTP_ACTIVE_DELAY_MECHANISM == PTP_DELAY_MECHANISM_P2P
    ptp_slave_p2p_try_offset();
#else
    ptp_slave_schedule_delay_req();
#endif
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_followup(const ptp_header_t *hdr, const ptp_timestamp_t *precise_origin_ts)
{
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.state == PTP_SLAVE_WAIT_FOLLOWUP) && (hdr->sequence_id == g_ptp_slave.sync_seq_id))
  {
    g_ptp_slave.t1 = *precise_origin_ts;
    g_ptp_slave.sync_correction_ns += hdr->correction_ns;
    g_ptp_slave.state = PTP_SLAVE_SYNC_COMPLETE;
#if PTP_ACTIVE_DELAY_MECHANISM == PTP_DELAY_MECHANISM_P2P
    ptp_slave_p2p_try_offset();
#else
    ptp_slave_schedule_delay_req();
#endif
  }
  /* else: stale/mismatched Follow_Up - drop silently */

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_announce(const ptp_header_t *hdr, int16_t current_utc_offset)
{
  if (hdr->domain_number != PTP_SLAVE_DOMAIN)
  {
    return;
  }

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  /* No BMCA: only the master whose Sync is followed counts, so nothing is taken before the first Sync */
  if (ptp_port_identity_equal(&hdr->source_port_identity, &g_ptp_slave.master_identity))
  {
    bool timescale = (hdr->flags & PTP_FLAG_PTP_TIMESCALE) != 0U;
    bool valid = (hdr->flags & PTP_FLAG_UTC_OFFSET_VALID) != 0U;
    uint32_t word = 1U | (timescale ? 2U : 0U) | (valid ? 4U : 0U) |
                    ((uint32_t)(uint16_t)current_utc_offset << 16);
    if (word != g_ptp_slave.announce_word)
    {
      printf("PTP: master timescale %s, UTC offset %d s (%s)\r\n", timescale ? "PTP" : "ARB",
             (int)current_utc_offset, valid ? "valid" : "not valid");
    }
    g_ptp_slave.announce_word = word;
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

ptp_announce_info_t ptp_slave_announce_info(void)
{
  uint32_t word = g_ptp_slave.announce_word;
  ptp_announce_info_t info = {
    .received = (word & 1U) != 0U,
    .ptp_timescale = (word & 2U) != 0U,
    .utc_offset_valid = (word & 4U) != 0U,
    .utc_offset_s = (int16_t)(uint16_t)(word >> 16),
  };
  return info;
}

bool ptp_slave_utc_offset(int16_t *offset_s)
{
  ptp_announce_info_t info = ptp_slave_announce_info();
  if (!info.received)
  {
    return false;
  }
  if (!info.ptp_timescale)
  {
    *offset_s = 0;
    return true;
  }
  if (!info.utc_offset_valid)
  {
    return false;
  }
  *offset_s = info.utc_offset_s;
  return true;
}

/**
 * @brief Computes the P2P offset and feeds the servo, then returns to idle.
 *
 * Combines the Sync's t1/t2 and correctionField with the latest peer path delay; skipped if no
 * path delay has been measured yet. Caller must hold g_ptp_slave.lock.
 */
static void ptp_slave_p2p_try_offset(void)
{
  if (g_ptp_slave.mean_path_delay_valid)
  {
    int64_t t1_ns = ptp_timestamp_to_ns(&g_ptp_slave.t1);
    int64_t t2_ns = ptp_timestamp_to_ns(&g_ptp_slave.t2);
    int64_t offset_ns = (t2_ns - t1_ns) - g_ptp_slave.mean_path_delay_ns - g_ptp_slave.sync_correction_ns;

    ptp_print_signed_ns("PTP offset (P2P) = ", offset_ns);
    if (PTP_VERBOSE) { ptp_print_time_of_day(); }
    ptp_servo_feed(offset_ns, t1_ns, g_ptp_slave.mean_path_delay_ns);
  }
  else
  {
    printf("PTP: Sync complete but no path delay measurement yet - skipping offset\r\n");
  }

  g_ptp_slave.state = PTP_SLAVE_IDLE;
}

/**
 * @brief Delay_Req timer: asks the Ethernet task to send the Delay_Req.
 * @param xTimer Unused.
 */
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
    return 0;  /* buffer too small */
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

  /* Delay_Req body: originTimestamp, zeroed */
  ptp_write_zero_timestamp(&frame_buf[14 + 34]);

  return seq;
}

err_t ptp_send_delay_req(void)
{
  uint8_t frame_buf[PTP_DELAY_REQ_FRAME_LEN];
  uint16_t seq = ptp_build_delay_req_frame(&g_ptp_slave, frame_buf, sizeof(frame_buf));
  PTP_TRACE("PTP: sending DELAY_REQ seq=%u\r\n", seq);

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
    PTP_TRACE("PTP: t3 captured for seq=%u\r\n", hdr->sequence_id);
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
    return;  /* addressed to another slave */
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

      ptp_print_signed_ns("PTP offset (E2E) = ", offset_ns);
      if (PTP_VERBOSE)
      {
        ptp_print_signed_ns("PTP path_delay (E2E) = ", delay_ns);
        ptp_print_time_of_day();
      }

      ptp_servo_feed(offset_ns, t1_ns, delay_ns);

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

/* --- Peer delay (P2P) --- */

/**
 * @brief Abandons the peer delay cycle in progress and returns to idle. Caller must hold g_ptp_slave.lock.
 * @param reason Logged with the abandoned sequence ID.
 */
static void ptp_slave_abandon_pdelay_cycle(const char *reason)
{
  xTimerStop(g_ptp_slave.pdelay_resp_timeout_timer, 0);
  g_ptp_slave.pdelay_t1_valid = false;
  printf("PTP: abandoning pdelay cycle (seq=%u) - %s\r\n", g_ptp_slave.pending_pdelay_req_seq, reason);
  g_ptp_slave.pdelay_state = PTP_PDELAY_IDLE;
}

/**
 * @brief Pdelay response timeout: abandons the cycle if still waiting.
 * @param xTimer Unused.
 */
static void ptp_pdelay_resp_timeout_cb(TimerHandle_t xTimer)
{
  (void)xTimer;
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  /* Response may have arrived in the same tick the timer fired */
  if ((g_ptp_slave.pdelay_state == PTP_PDELAY_WAIT_RESP) ||
      (g_ptp_slave.pdelay_state == PTP_PDELAY_WAIT_RESP_FOLLOWUP))
  {
    ptp_slave_abandon_pdelay_cycle("Pdelay_Resp timeout");
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

/**
 * @brief Computes mean_path_delay_ns from pdelay_t1..t4 and the correction, then returns to idle.
 *
 * Dropped if t1 was never captured. Caller must hold g_ptp_slave.lock.
 */
static void ptp_slave_pdelay_finalize(void)
{
  xTimerStop(g_ptp_slave.pdelay_resp_timeout_timer, 0);

  if (!g_ptp_slave.pdelay_t1_valid)
  {
    printf("PTP: Pdelay cycle seq=%u finalized before t1 was captured - dropping\r\n",
           g_ptp_slave.pending_pdelay_req_seq);
    g_ptp_slave.pdelay_state = PTP_PDELAY_IDLE;
    return;
  }

  int64_t t1_ns = ptp_timestamp_to_ns(&g_ptp_slave.pdelay_t1);
  int64_t t2_ns = ptp_timestamp_to_ns(&g_ptp_slave.pdelay_t2);
  int64_t t3_ns = g_ptp_slave.pdelay_t3_ns;
  int64_t t4_ns = ptp_timestamp_to_ns(&g_ptp_slave.pdelay_t4);

  g_ptp_slave.mean_path_delay_ns =
      ((t4_ns - t1_ns) - (t3_ns - t2_ns) - g_ptp_slave.pdelay_correction_ns) / 2;
  g_ptp_slave.mean_path_delay_valid = true;

  if (PTP_VERBOSE) { ptp_print_signed_ns("PTP path_delay (P2P) = ", g_ptp_slave.mean_path_delay_ns); }

  g_ptp_slave.pdelay_state = PTP_PDELAY_IDLE;
}

/**
 * @brief Pdelay_Req timer: asks the Ethernet task to send the next Pdelay_Req.
 * @param xTimer Unused.
 */
static void ptp_pdelay_req_timer_cb(TimerHandle_t xTimer)
{
  (void)xTimer;
  eth_interface_post_ptp_pdelay_req();
}

void ptp_slave_start_pdelay_cycle(void)
{
  if (xTimerIsTimerActive(g_ptp_slave.pdelay_req_timer) == pdFALSE)
  {
    xTimerStart(g_ptp_slave.pdelay_req_timer, 0);
  }
}

uint16_t ptp_build_pdelay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len)
{
  if (buf_len < PTP_PDELAY_REQ_FRAME_LEN)
  {
    return 0;  /* buffer too small */
  }

  xSemaphoreTake(ctx->lock, portMAX_DELAY);
  uint16_t seq = ctx->pdelay_req_seq_id++;
  ptp_port_identity_t local = ctx->local_identity;
  uint8_t src_mac[6];
  memcpy(src_mac, ctx->local_mac, 6);
  xSemaphoreGive(ctx->lock);

  /* Ethernet header (peer-delay multicast) */
  memcpy(&frame_buf[0], PTP_PDELAY_MULTICAST_MAC, 6);
  memcpy(&frame_buf[6], src_mac, 6);
  frame_buf[12] = PTP_ETHERTYPE_HIGH;
  frame_buf[13] = PTP_ETHERTYPE_LOW;

  /* PTP common header */
  ptp_header_t hdr = {0};
  hdr.message_type         = PTP_MSGTYPE_PDELAY_REQ;
  hdr.version_ptp           = 2;
  hdr.message_length        = PTP_MSG_LEN_PDELAY;
  hdr.domain_number         = PTP_PDELAY_DOMAIN;
  hdr.flags                 = 0;
  hdr.sequence_id            = seq;
  hdr.control_field          = PTP_CTRL_ALL_OTHERS;
  hdr.log_message_interval   = PTP_LOG_MSG_INTERVAL_UNUSED;
  hdr.source_port_identity   = local;

  ptp_write_header(&frame_buf[14], &hdr);

  /* Pdelay_Req body: originTimestamp (10B) + reserved (10B), zeroed */
  ptp_write_zero_timestamp(&frame_buf[14 + 34]);
  ptp_write_zero_timestamp(&frame_buf[14 + 44]);

  return seq;
}

err_t ptp_send_pdelay_req(void)
{
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);
  if (g_ptp_slave.pdelay_state != PTP_PDELAY_IDLE)
  {
    /* Should already have timed out (timeout < interval); guards against timer jitter */
    ptp_slave_abandon_pdelay_cycle("new Pdelay_Req cycle starting");
  }
  xSemaphoreGive(g_ptp_slave.lock);

  uint8_t frame_buf[PTP_PDELAY_REQ_FRAME_LEN];
  uint16_t seq = ptp_build_pdelay_req_frame(&g_ptp_slave, frame_buf, sizeof(frame_buf));
  PTP_TRACE("PTP: sending PDELAY_REQ seq=%u\r\n", seq);

  struct pbuf *p = pbuf_alloc(PBUF_RAW, PTP_PDELAY_REQ_FRAME_LEN, PBUF_RAM);
  if (p == NULL)
  {
    return ERR_MEM;
  }
  memcpy(p->payload, frame_buf, PTP_PDELAY_REQ_FRAME_LEN);

  err_t err = lwip_eth_interface_low_level_output(g_ptp_slave.p_netif, p);
  pbuf_free(p);

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);
  g_ptp_slave.pending_pdelay_req_seq = seq;
  g_ptp_slave.pdelay_t1_valid = false;
  g_ptp_slave.pdelay_state = PTP_PDELAY_WAIT_RESP;
  xTimerStart(g_ptp_slave.pdelay_resp_timeout_timer, 0);
  xSemaphoreGive(g_ptp_slave.lock);

  return err;
}

void ptp_slave_handle_pdelay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t1)
{
  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.pdelay_state == PTP_PDELAY_WAIT_RESP) &&
      (hdr->sequence_id == g_ptp_slave.pending_pdelay_req_seq))
  {
    g_ptp_slave.pdelay_t1 = t1;
    g_ptp_slave.pdelay_t1_valid = true;
    PTP_TRACE("PTP: pdelay t1 captured for seq=%u\r\n", hdr->sequence_id);
  }
  else
  {
    printf("PTP: Pdelay_Req TX completion for seq=%u ignored (pdelay_state=%d pending_seq=%u)\r\n",
           hdr->sequence_id, g_ptp_slave.pdelay_state, g_ptp_slave.pending_pdelay_req_seq);
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_pdelay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t2,
                                   ptp_timestamp_t t4, const ptp_port_identity_t *requesting_identity,
                                   int64_t correction_ns)
{
  if (hdr->domain_number != PTP_PDELAY_DOMAIN)
  {
    return;
  }
  if (!ptp_port_identity_equal(requesting_identity, &g_ptp_slave.local_identity))
  {
    return;  /* addressed to another port */
  }

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.pdelay_state == PTP_PDELAY_WAIT_RESP) &&
      (hdr->sequence_id == g_ptp_slave.pending_pdelay_req_seq))
  {
    g_ptp_slave.pdelay_t2 = *t2;
    g_ptp_slave.pdelay_t4 = t4;

    if (hdr->flags & PTP_FLAG_TWO_STEP)
    {
      g_ptp_slave.pdelay_correction_ns = correction_ns;
      g_ptp_slave.pdelay_state = PTP_PDELAY_WAIT_RESP_FOLLOWUP;
      PTP_TRACE("PTP: Pdelay_Resp seq=%u two-step, waiting for Pdelay_Resp_Follow_Up\r\n",
             hdr->sequence_id);
    }
    else
    {
      /* One-step: correctionField carries the peer's turnaround time (t3 - t2) */
      int64_t t2_ns = ptp_timestamp_to_ns(&g_ptp_slave.pdelay_t2);
      g_ptp_slave.pdelay_t3_ns = t2_ns + correction_ns;
      g_ptp_slave.pdelay_correction_ns = 0;
      PTP_TRACE("PTP: Pdelay_Resp seq=%u one-step, derived t3 from correctionField\r\n",
             hdr->sequence_id);
      ptp_slave_pdelay_finalize();
    }
  }
  else
  {
    printf("PTP: Pdelay_Resp seq=%u dropped (pdelay_state=%d pending_seq=%u)\r\n",
           hdr->sequence_id, g_ptp_slave.pdelay_state, g_ptp_slave.pending_pdelay_req_seq);
  }

  xSemaphoreGive(g_ptp_slave.lock);
}

void ptp_slave_handle_pdelay_resp_followup(const ptp_header_t *hdr, const ptp_timestamp_t *t3,
                                            const ptp_port_identity_t *requesting_identity)
{
  if (hdr->domain_number != PTP_PDELAY_DOMAIN)
  {
    return;
  }
  if (!ptp_port_identity_equal(requesting_identity, &g_ptp_slave.local_identity))
  {
    return;  /* addressed to another port */
  }

  xSemaphoreTake(g_ptp_slave.lock, portMAX_DELAY);

  if ((g_ptp_slave.pdelay_state == PTP_PDELAY_WAIT_RESP_FOLLOWUP) &&
      (hdr->sequence_id == g_ptp_slave.pending_pdelay_req_seq))
  {
    g_ptp_slave.pdelay_t3_ns = ptp_timestamp_to_ns(t3);
    g_ptp_slave.pdelay_correction_ns += hdr->correction_ns;
    ptp_slave_pdelay_finalize();
  }
  else
  {
    printf("PTP: Pdelay_Resp_Follow_Up seq=%u dropped (pdelay_state=%d pending_seq=%u)\r\n",
           hdr->sequence_id, g_ptp_slave.pdelay_state, g_ptp_slave.pending_pdelay_req_seq);
  }

  xSemaphoreGive(g_ptp_slave.lock);
}