#ifndef PTP_SLAVE_H
#define PTP_SLAVE_H

#include "ptp_protocol.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "timers.h"
#include "lwip/netif.h"
#include "lwip/err.h"
#include <stdbool.h>
#include <string.h>

/* Eth header (14B, no VLAN) + PTP common header (34B) + Delay_Req body (10B) */
#define PTP_DELAY_REQ_FRAME_LEN  (14U + PTP_MSG_LEN_DELAY_REQ)

/* Randomized Delay_Req scheduling window: [0, 2^N) seconds. N=0 -> 1s window. */
#define PTP_LOG_MIN_DELAY_REQ_INTERVAL  0

/* Deadline for a Delay_Resp to arrive after we send a Delay_Req, before we give up on
 * the cycle and reset to IDLE. 500ms is generous for a single-switch LAN round trip -
 * tighten once real round-trip times are observed in the lab. */
#define PTP_DELAY_RESP_TIMEOUT_MS  500

#define PTP_SLAVE_DOMAIN  0

typedef enum {
  PTP_SLAVE_IDLE = 0,
  PTP_SLAVE_WAIT_FOLLOWUP,
  PTP_SLAVE_SYNC_COMPLETE,
  PTP_SLAVE_WAIT_DELAY_RESP,
} ptp_slave_state_t;

typedef struct {
  ptp_slave_state_t state;

  uint16_t sync_seq_id;
  uint16_t delay_req_seq_id;        /* our own monotonic counter, independent of sync_seq_id */
  uint16_t pending_delay_req_seq;   /* seq of the Delay_Req currently awaiting t3/t4 */
  uint8_t  domain_number;           /* echoed from the Sync we're tracking */

  ptp_timestamp_t t1;               /* from Sync (one-step) or Follow_Up (two-step) */
  ptp_timestamp_t t2;               /* RX timestamp of Sync */
  ptp_timestamp_t t3;               /* TX timestamp of our Delay_Req */
  ptp_timestamp_t t4;               /* receiveTimestamp from Delay_Resp */
  bool t3_valid;

  uint8_t  local_mac[6];
  ptp_port_identity_t local_identity;
  ptp_port_identity_t master_identity;  /* learned from Sync's source_port_identity */

  struct netif *p_netif;
  TimerHandle_t delay_req_timer;
  TimerHandle_t delay_resp_timeout_timer;   /* bounds time spent in PTP_SLAVE_WAIT_DELAY_RESP */

  SemaphoreHandle_t lock;
} ptp_slave_ctx_t;

/* Global slave context - one PTP port for now */
extern ptp_slave_ctx_t g_ptp_slave;

/* Call once at startup, from lwip_eth_interface_low_level_init after hwaddr is populated */
void ptp_slave_init(struct netif *p_netif);

/* Called from rx_complete_cb when a Sync/Follow_Up is received.
 * origin_ts is only meaningful when the Sync is one-step (hdr->flags has PTP_FLAG_TWO_STEP unset). */
void ptp_slave_handle_sync(const ptp_header_t *hdr, const ptp_timestamp_t *origin_ts, ptp_timestamp_t t2);
void ptp_slave_handle_followup(const ptp_header_t *hdr, const ptp_timestamp_t *precise_origin_ts);

/* Starts a randomized one-shot timer within [0, 2^PTP_LOG_MIN_DELAY_REQ_INTERVAL) seconds,
 * which fires ptp_send_delay_req(). Called internally once state reaches PTP_SLAVE_SYNC_COMPLETE. */
void ptp_slave_schedule_delay_req(void);

/* Builds a full Ethernet+PTP Delay_Req frame into frame_buf (must be >= PTP_DELAY_REQ_FRAME_LEN bytes).
 * Consumes and increments ctx->delay_req_seq_id under lock; returns the sequence ID used. */
uint16_t ptp_build_delay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len);

/* Builds and sends a Delay_Req via the existing LwIP TX path (t3 arrives async via tx_complete_cb). */
err_t ptp_send_delay_req(void);

/* Called from tx_complete_cb when a transmitted frame is identified as our Delay_Req */
void ptp_slave_handle_delay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t3);

/* Called from rx_complete_cb when a Delay_Resp is received */
void ptp_slave_handle_delay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t4,
                                  const ptp_port_identity_t *requesting_identity);

static inline bool ptp_port_identity_equal(const ptp_port_identity_t *a, const ptp_port_identity_t *b)
{
  return (a->port_number == b->port_number) && (memcmp(a->clock_identity.id, b->clock_identity.id, 8) == 0);
}

#endif /* PTP_SLAVE_H */