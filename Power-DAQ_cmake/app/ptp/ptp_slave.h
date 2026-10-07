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

/* Eth header (14B, no VLAN) + PTP common header (34B) + Pdelay body (20B) */
#define PTP_PDELAY_REQ_FRAME_LEN  (14U + PTP_MSG_LEN_PDELAY)

/* Randomized Delay_Req scheduling window: [0, 2^N) seconds. N=0 -> 1s window. */
#define PTP_LOG_MIN_DELAY_REQ_INTERVAL  0

/* Max wait for Delay_Resp before abandoning the cycle.
 * Decrease: faster recovery from lost responses; too low drops slow valid responses. */
#define PTP_DELAY_RESP_TIMEOUT_MS  500

/* Pdelay_Req period (fixed, link is point-to-point) and response timeout.
 * Lower interval: fresher path delay, more traffic. Timeout must stay below the interval. */
#define PTP_PDELAY_REQ_INTERVAL_MS  1000
#define PTP_PDELAY_RESP_TIMEOUT_MS  500

#define PTP_SLAVE_DOMAIN  0

/* Pdelay messages always use domain 0 (IEEE 1588-2008 11.4), independent of PTP_SLAVE_DOMAIN */
#define PTP_PDELAY_DOMAIN  0

/* Delay mechanism that feeds the servo. Pdelay measurement runs either way. */
#define PTP_DELAY_MECHANISM_E2E     0
#define PTP_DELAY_MECHANISM_P2P     1
#define PTP_ACTIVE_DELAY_MECHANISM  PTP_DELAY_MECHANISM_P2P

typedef enum {
  PTP_SLAVE_IDLE = 0,
  PTP_SLAVE_WAIT_FOLLOWUP,
  PTP_SLAVE_SYNC_COMPLETE,
  PTP_SLAVE_WAIT_DELAY_RESP,
} ptp_slave_state_t;

typedef enum {
  PTP_PDELAY_IDLE = 0,
  PTP_PDELAY_WAIT_RESP,
  PTP_PDELAY_WAIT_RESP_FOLLOWUP,
} ptp_pdelay_state_t;

typedef struct {
  ptp_slave_state_t state;

  uint16_t sync_seq_id;
  uint16_t delay_req_seq_id;        /* independent of sync_seq_id */
  uint16_t pending_delay_req_seq;   /* seq of the Delay_Req currently awaiting t3/t4 */
  uint8_t  domain_number;           /* from the current Sync */

  ptp_timestamp_t t1;               /* from Sync (one-step) or Follow_Up (two-step) */
  ptp_timestamp_t t2;               /* RX timestamp of Sync */
  int64_t sync_correction_ns;       /* Sync + Follow_Up correctionField (TC residence + upstream link delay) */
  ptp_timestamp_t t3;               /* TX timestamp of Delay_Req */
  ptp_timestamp_t t4;               /* receiveTimestamp from Delay_Resp */
  bool t3_valid;

  /* Peer delay (P2P), runs on its own timer independent of Sync */
  ptp_pdelay_state_t pdelay_state;
  uint16_t pdelay_req_seq_id;
  uint16_t pending_pdelay_req_seq;

  ptp_timestamp_t pdelay_t1;         /* TX timestamp of Pdelay_Req */
  ptp_timestamp_t pdelay_t2;         /* requestReceiptTimestamp from Pdelay_Resp */
  int64_t         pdelay_t3_ns;      /* peer's Pdelay_Resp TX time; ns since one-step derives it from correctionField */
  ptp_timestamp_t pdelay_t4;         /* RX timestamp of Pdelay_Resp */
  int64_t         pdelay_correction_ns; /* two-step: Pdelay_Resp + Pdelay_Resp_Follow_Up correctionField */
  bool pdelay_t1_valid;

  int64_t mean_path_delay_ns;
  bool    mean_path_delay_valid;

  uint8_t  local_mac[6];
  ptp_port_identity_t local_identity;
  ptp_port_identity_t master_identity;  /* learned from Sync's source_port_identity */

  struct netif *p_netif;
  TimerHandle_t delay_req_timer;
  TimerHandle_t delay_resp_timeout_timer;   /* bounds time spent in PTP_SLAVE_WAIT_DELAY_RESP */
  TimerHandle_t pdelay_req_timer;           /* auto-reload */
  TimerHandle_t pdelay_resp_timeout_timer;  /* bounds time spent waiting on Pdelay_Resp/Follow_Up */

  SemaphoreHandle_t lock;
} ptp_slave_ctx_t;

/* Single PTP port */
extern ptp_slave_ctx_t g_ptp_slave;

/* Call once from lwip_eth_interface_low_level_init, after hwaddr is set */
void ptp_slave_init(struct netif *p_netif);

/* origin_ts is only used for one-step Sync */
void ptp_slave_handle_sync(const ptp_header_t *hdr, const ptp_timestamp_t *origin_ts, ptp_timestamp_t t2);
void ptp_slave_handle_followup(const ptp_header_t *hdr, const ptp_timestamp_t *precise_origin_ts);

/* Sends a Delay_Req after a random delay in [0, 2^PTP_LOG_MIN_DELAY_REQ_INTERVAL) s */
void ptp_slave_schedule_delay_req(void);

/* frame_buf must be >= PTP_DELAY_REQ_FRAME_LEN bytes. Returns the sequence ID used. */
uint16_t ptp_build_delay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len);

/* t3 arrives asynchronously via tx_complete_cb */
err_t ptp_send_delay_req(void);

void ptp_slave_handle_delay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t3);

void ptp_slave_handle_delay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t4,
                                  const ptp_port_identity_t *requesting_identity);

/* --- Peer delay (P2P) --- */

/* Starts the periodic Pdelay_Req timer; no-op if already running */
void ptp_slave_start_pdelay_cycle(void);

/* frame_buf must be >= PTP_PDELAY_REQ_FRAME_LEN bytes. Returns the sequence ID used. */
uint16_t ptp_build_pdelay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len);

/* t1 arrives asynchronously via tx_complete_cb */
err_t ptp_send_pdelay_req(void);

void ptp_slave_handle_pdelay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t1);

/* t2 is requestReceiptTimestamp, t4 is the local RX timestamp. correction_ns carries the peer's
 * turnaround time (one-step) or part of it (two-step, summed with the Follow_Up's correctionField). */
void ptp_slave_handle_pdelay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t2,
                                   ptp_timestamp_t t4, const ptp_port_identity_t *requesting_identity,
                                   int64_t correction_ns);

/* Two-step only */
void ptp_slave_handle_pdelay_resp_followup(const ptp_header_t *hdr, const ptp_timestamp_t *t3,
                                            const ptp_port_identity_t *requesting_identity);

static inline bool ptp_port_identity_equal(const ptp_port_identity_t *a, const ptp_port_identity_t *b)
{
  return (a->port_number == b->port_number) && (memcmp(a->clock_identity.id, b->clock_identity.id, 8) == 0);
}

#endif /* PTP_SLAVE_H */
