/**
 * @file ptp_slave.h
 * @brief Single-port PTP ordinary-clock slave: Sync/Follow_Up, E2E and P2P delay measurement, Announce.
 *
 * Measures the offset from the master and feeds it to the servo (ptp_servo.h). No BMCA: the slave
 * follows whichever master's Sync it receives on PTP_SLAVE_DOMAIN.
 */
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

/** @brief Delay_Req frame length: Eth header (14B, no VLAN) + PTP common header (34B) + Delay_Req body (10B). */
#define PTP_DELAY_REQ_FRAME_LEN  (14U + PTP_MSG_LEN_DELAY_REQ)

/** @brief Pdelay_Req frame length: Eth header (14B, no VLAN) + PTP common header (34B) + Pdelay body (20B). */
#define PTP_PDELAY_REQ_FRAME_LEN  (14U + PTP_MSG_LEN_PDELAY)

/** @brief Randomized Delay_Req scheduling window: [0, 2^N) seconds. N=0 -> 1s window. */
#define PTP_LOG_MIN_DELAY_REQ_INTERVAL  0

/**
 * @brief Max wait for Delay_Resp before abandoning the cycle.
 *
 * Decrease: faster recovery from lost responses; too low drops slow valid responses.
 */
#define PTP_DELAY_RESP_TIMEOUT_MS  500

/** @name Peer delay timing
 *  Pdelay_Req period (fixed, link is point-to-point) and response timeout.
 *  Lower interval: fresher path delay, more traffic. Timeout must stay below the interval.
 *  @{ */
#define PTP_PDELAY_REQ_INTERVAL_MS  1000   /**< Pdelay_Req period */
#define PTP_PDELAY_RESP_TIMEOUT_MS  500    /**< Max wait for Pdelay_Resp / Pdelay_Resp_Follow_Up */
/** @} */

/** @brief PTP domain whose Sync, Follow_Up and Announce are followed. */
#define PTP_SLAVE_DOMAIN  0

/** @brief Pdelay messages always use domain 0 (IEEE 1588-2008 11.4), independent of PTP_SLAVE_DOMAIN. */
#define PTP_PDELAY_DOMAIN  0

/** @name Delay mechanism
 *  Delay mechanism that feeds the servo. Pdelay measurement runs either way.
 *  @{ */
#define PTP_DELAY_MECHANISM_E2E     0   /**< End-to-end: Delay_Req / Delay_Resp */
#define PTP_DELAY_MECHANISM_P2P     1   /**< Peer-to-peer: Pdelay_Req / Pdelay_Resp */
#define PTP_ACTIVE_DELAY_MECHANISM  PTP_DELAY_MECHANISM_P2P   /**< Mechanism in use */
/** @} */

/** @brief TAI - UTC used until the master's Announce gives one (37 s since 2017-01-01). */
#define PTP_DEFAULT_UTC_OFFSET_S  37

/** @brief Sync / E2E delay cycle state. */
typedef enum {
  PTP_SLAVE_IDLE = 0,          /**< Waiting for a Sync */
  PTP_SLAVE_WAIT_FOLLOWUP,     /**< Two-step Sync received, waiting for its Follow_Up (t1) */
  PTP_SLAVE_SYNC_COMPLETE,     /**< t1 and t2 known */
  PTP_SLAVE_WAIT_DELAY_RESP,   /**< E2E: Delay_Req sent, waiting for t3 and Delay_Resp (t4) */
} ptp_slave_state_t;

/** @brief Peer delay cycle state. */
typedef enum {
  PTP_PDELAY_IDLE = 0,             /**< No Pdelay_Req outstanding */
  PTP_PDELAY_WAIT_RESP,            /**< Pdelay_Req sent, waiting for Pdelay_Resp */
  PTP_PDELAY_WAIT_RESP_FOLLOWUP,   /**< Two-step Pdelay_Resp received, waiting for its Follow_Up */
} ptp_pdelay_state_t;

/** @brief Slave port context. Fields are protected by @c lock unless noted. */
typedef struct {
  ptp_slave_state_t state;          /**< Sync / E2E cycle state */

  uint16_t sync_seq_id;             /**< sequenceId of the current Sync */
  uint16_t delay_req_seq_id;        /**< Next Delay_Req sequenceId; independent of sync_seq_id */
  uint16_t pending_delay_req_seq;   /**< Seq of the Delay_Req currently awaiting t3/t4 */
  uint8_t  domain_number;           /**< From the current Sync */

  ptp_timestamp_t t1;               /**< From Sync (one-step) or Follow_Up (two-step) */
  ptp_timestamp_t t2;               /**< RX timestamp of Sync */
  int64_t sync_correction_ns;       /**< Sync + Follow_Up correctionField (TC residence + upstream link delay) */
  ptp_timestamp_t t3;               /**< TX timestamp of Delay_Req */
  ptp_timestamp_t t4;               /**< receiveTimestamp from Delay_Resp */
  bool t3_valid;                    /**< t3 captured for pending_delay_req_seq */

  /* Peer delay (P2P), runs on its own timer independent of Sync */
  ptp_pdelay_state_t pdelay_state;   /**< Peer delay cycle state */
  uint16_t pdelay_req_seq_id;        /**< Next Pdelay_Req sequenceId */
  uint16_t pending_pdelay_req_seq;   /**< Seq of the Pdelay_Req currently awaiting a response */

  ptp_timestamp_t pdelay_t1;         /**< TX timestamp of Pdelay_Req */
  ptp_timestamp_t pdelay_t2;         /**< requestReceiptTimestamp from Pdelay_Resp */
  int64_t         pdelay_t3_ns;      /**< Peer's Pdelay_Resp TX time; ns since one-step derives it from correctionField */
  ptp_timestamp_t pdelay_t4;         /**< RX timestamp of Pdelay_Resp */
  int64_t         pdelay_correction_ns; /**< Two-step: Pdelay_Resp + Pdelay_Resp_Follow_Up correctionField */
  bool pdelay_t1_valid;              /**< pdelay_t1 captured for pending_pdelay_req_seq */

  int64_t mean_path_delay_ns;        /**< Latest peer mean path delay */
  bool    mean_path_delay_valid;     /**< At least one Pdelay cycle has completed */

  uint8_t  local_mac[6];                /**< This port's MAC */
  ptp_port_identity_t local_identity;   /**< This port's identity, derived from local_mac */
  ptp_port_identity_t master_identity;  /**< Learned from Sync's source_port_identity */

  /**
   * The master's last Announce, packed so other tasks can read it in one load without the lock:
   * bit 0 received, bit 1 ptpTimescale, bit 2 currentUtcOffsetValid, bits 16..31 currentUtcOffset.
   * Cleared when the master changes. Read with ptp_slave_announce_info().
   */
  volatile uint32_t announce_word;

  struct netif *p_netif;                    /**< Interface PTP frames are sent on */
  TimerHandle_t delay_req_timer;            /**< One-shot, fires the randomized Delay_Req */
  TimerHandle_t delay_resp_timeout_timer;   /**< Bounds time spent in PTP_SLAVE_WAIT_DELAY_RESP */
  TimerHandle_t pdelay_req_timer;           /**< Auto-reload, PTP_PDELAY_REQ_INTERVAL_MS */
  TimerHandle_t pdelay_resp_timeout_timer;  /**< Bounds time spent waiting on Pdelay_Resp/Follow_Up */

  SemaphoreHandle_t lock;                   /**< Mutex guarding this struct */
} ptp_slave_ctx_t;

/** @brief The single PTP port. */
extern ptp_slave_ctx_t g_ptp_slave;

/**
 * @brief Initialises the slave context and creates its timers. Repeated calls are ignored.
 *
 * Call once from lwip_eth_interface_low_level_init, after hwaddr is set.
 *
 * @param p_netif Interface to send PTP frames on; its MAC gives the port identity.
 */
void ptp_slave_init(struct netif *p_netif);

/**
 * @brief Handles a received Sync.
 *
 * Abandons any E2E cycle in progress, records t2 and the master, and starts the Pdelay cycle if it
 * isn't running. A one-step Sync completes the measurement; a two-step one waits for Follow_Up.
 * Sync from other domains is ignored.
 *
 * @param hdr       Parsed header.
 * @param origin_ts originTimestamp; only used for one-step Sync.
 * @param t2        Hardware RX timestamp.
 */
void ptp_slave_handle_sync(const ptp_header_t *hdr, const ptp_timestamp_t *origin_ts, ptp_timestamp_t t2);

/**
 * @brief Handles a Follow_Up: takes t1 and adds its correctionField, completing a two-step Sync.
 *
 * Dropped silently unless it matches the Sync being waited on.
 *
 * @param hdr               Parsed header.
 * @param precise_origin_ts preciseOriginTimestamp (t1).
 */
void ptp_slave_handle_followup(const ptp_header_t *hdr, const ptp_timestamp_t *precise_origin_ts);

/**
 * @brief Records the timescale and UTC offset from the current master's Announce.
 *
 * Announces from other masters or domains are ignored, as is anything before the first Sync.
 *
 * @param hdr                Parsed header.
 * @param current_utc_offset The Announce body's currentUtcOffset (int16 at offset 44).
 */
void ptp_slave_handle_announce(const ptp_header_t *hdr, int16_t current_utc_offset);

/** @brief The current master's Announce, unpacked from ptp_slave_ctx_t::announce_word. */
typedef struct {
  bool    received;          /**< An Announce from the current master has arrived */
  bool    ptp_timescale;     /**< The master's time is TAI; otherwise ARB */
  bool    utc_offset_valid;  /**< The master flags utc_offset_s as valid */
  int16_t utc_offset_s;      /**< TAI - UTC */
} ptp_announce_info_t;

/**
 * @brief Returns what the current master has announced. Safe from any task.
 * @return Unpacked Announce info; all false/0 until one arrives.
 */
ptp_announce_info_t ptp_slave_announce_info(void);

/**
 * @brief TAI - UTC to subtract from PTP time, per the master's Announce. Safe from any task.
 *
 * That's the master's currentUtcOffset, or 0 on an ARB timescale.
 *
 * @param[out] offset_s Receives the offset in seconds; untouched when returning false.
 * @return False until an Announce gives a usable value; callers then fall back to
 *         PTP_DEFAULT_UTC_OFFSET_S.
 */
bool ptp_slave_utc_offset(int16_t *offset_s);

/** @brief Sends a Delay_Req after a random delay in [0, 2^PTP_LOG_MIN_DELAY_REQ_INTERVAL) s. */
void ptp_slave_schedule_delay_req(void);

/**
 * @brief Builds a Delay_Req frame and consumes the next Delay_Req sequence ID.
 * @param ctx           Slave context; its lock is taken briefly.
 * @param[out] frame_buf Frame buffer.
 * @param buf_len       Size of @p frame_buf; must be >= PTP_DELAY_REQ_FRAME_LEN.
 * @return The sequence ID used, or 0 if the buffer is too small.
 */
uint16_t ptp_build_delay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len);

/**
 * @brief Sends a Delay_Req and starts waiting for its Delay_Resp.
 *
 * t3 arrives asynchronously via the TX-complete callback.
 *
 * @return ERR_MEM if no pbuf, otherwise the low-level output result.
 */
err_t ptp_send_delay_req(void);

/**
 * @brief Records t3 for the outstanding Delay_Req.
 * @param hdr Header of the sent Delay_Req.
 * @param t3  Hardware TX timestamp.
 */
void ptp_slave_handle_delay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t3);

/**
 * @brief Handles a Delay_Resp: completes the E2E measurement and feeds the servo.
 *
 * Ignored unless addressed to this port and matching the outstanding Delay_Req.
 *
 * @param hdr                 Parsed header.
 * @param t4                  receiveTimestamp.
 * @param requesting_identity requestingPortIdentity.
 */
void ptp_slave_handle_delay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t4,
                                  const ptp_port_identity_t *requesting_identity);

/* --- Peer delay (P2P) --- */

/** @brief Starts the periodic Pdelay_Req timer; no-op if already running. */
void ptp_slave_start_pdelay_cycle(void);

/**
 * @brief Builds a Pdelay_Req frame and consumes the next Pdelay_Req sequence ID.
 * @param ctx           Slave context; its lock is taken briefly.
 * @param[out] frame_buf Frame buffer.
 * @param buf_len       Size of @p frame_buf; must be >= PTP_PDELAY_REQ_FRAME_LEN.
 * @return The sequence ID used, or 0 if the buffer is too small.
 */
uint16_t ptp_build_pdelay_req_frame(ptp_slave_ctx_t *ctx, uint8_t *frame_buf, size_t buf_len);

/**
 * @brief Sends a Pdelay_Req, abandoning any cycle still outstanding, and starts waiting for the response.
 *
 * t1 arrives asynchronously via the TX-complete callback.
 *
 * @return ERR_MEM if no pbuf, otherwise the low-level output result.
 */
err_t ptp_send_pdelay_req(void);

/**
 * @brief Records t1 for the outstanding Pdelay_Req.
 * @param hdr Header of the sent Pdelay_Req.
 * @param t1  Hardware TX timestamp.
 */
void ptp_slave_handle_pdelay_req_tx(const ptp_header_t *hdr, ptp_timestamp_t t1);

/**
 * @brief Handles a Pdelay_Resp.
 *
 * One-step: derives t3 and completes the path delay measurement. Two-step: waits for
 * Pdelay_Resp_Follow_Up. Ignored unless addressed to this port and matching the outstanding request.
 *
 * @param hdr                 Parsed header.
 * @param t2                  requestReceiptTimestamp.
 * @param t4                  Local hardware RX timestamp.
 * @param requesting_identity requestingPortIdentity.
 * @param correction_ns       correctionField: the peer's turnaround time (one-step) or part of it
 *                            (two-step, summed with the Follow_Up's correctionField).
 */
void ptp_slave_handle_pdelay_resp(const ptp_header_t *hdr, const ptp_timestamp_t *t2,
                                   ptp_timestamp_t t4, const ptp_port_identity_t *requesting_identity,
                                   int64_t correction_ns);

/**
 * @brief Handles a Pdelay_Resp_Follow_Up (two-step only), completing the path delay measurement.
 * @param hdr                 Parsed header.
 * @param t3                  responseOriginTimestamp.
 * @param requesting_identity requestingPortIdentity.
 */
void ptp_slave_handle_pdelay_resp_followup(const ptp_header_t *hdr, const ptp_timestamp_t *t3,
                                            const ptp_port_identity_t *requesting_identity);

/**
 * @brief Compares two port identities.
 * @param a First identity.
 * @param b Second identity.
 * @return True if clock identity and port number both match.
 */
static inline bool ptp_port_identity_equal(const ptp_port_identity_t *a, const ptp_port_identity_t *b)
{
  return (a->port_number == b->port_number) && (memcmp(a->clock_identity.id, b->clock_identity.id, 8) == 0);
}

#endif /* PTP_SLAVE_H */
