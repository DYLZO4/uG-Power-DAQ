#ifndef PTP_SERVO_H
#define PTP_SERVO_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"

typedef enum {
  PTP_SERVO_UNLOCKED = 0,   /* no sample yet */
  PTP_SERVO_FREQ_EST,       /* addend held at nominal, measuring oscillator drift */
  PTP_SERVO_LOCKED,         /* integrator pre-loaded, PI loop running */
} ptp_servo_state_t;

typedef struct {
  ptp_servo_state_t state;
  int64_t est_offset_ns;       /* first sample of the frequency estimate */
  int64_t est_master_ns;
  uint32_t nominal_addend;
  int32_t addend_correction;   /* P + I, clamped, applied on top of nominal */
  int64_t integral_accum;      /* addend units x PTP_SERVO_KI_DEN, so sub-unit steps aren't truncated */
  int64_t last_offset_ns;
  uint32_t lock_count;         /* consecutive PI-loop offsets inside PTP_SERVO_LOCK_THRESHOLD_NS */
  TickType_t last_feed_tick;
} ptp_servo_t;

extern ptp_servo_t g_ptp_servo;

/* Result of the latest servo update, for publishing. Copied out with ptp_servo_status(). */
typedef struct {
  uint32_t seq;               /* +1 per update; 0 until the first Sync is measured */
  int64_t master_time_ns;     /* master's t1 for that Sync, PTP time (TAI) */
  int64_t offset_ns;          /* measured offset from the master */
  int64_t path_delay_ns;      /* mean path delay used for it */
  int32_t freq_ppb;           /* frequency correction applied, relative to the nominal addend */
  uint8_t state;              /* ptp_servo_state_t after the update */
  bool locked;                /* ptp_servo_is_locked() after the update */
  bool stepped;               /* the update stepped the clock */
} ptp_servo_status_t;

/* Call once at startup, after ptp_core_init() has programmed the nominal addend */
void ptp_servo_init(void);

/* Feeds a new offset measurement (ns) into the servo. master_time_ns is the master's
 * timestamp (t1) of the same Sync, used as the time base for the frequency estimate.
 * path_delay_ns is only recorded for ptp_servo_status(). */
void ptp_servo_feed(int64_t offset_ns, int64_t master_time_ns, int64_t path_delay_ns);

/* Copies the latest update's result; safe from any task. False if there hasn't been one. */
bool ptp_servo_status(ptp_servo_status_t *out);

/* PI loop running, last PTP_SERVO_LOCK_COUNT offsets within PTP_SERVO_LOCK_THRESHOLD_NS, and a
 * Sync within PTP_SERVO_STALE_MS. Flags DAQ timestamps; the loop doesn't use it. */
bool ptp_servo_is_locked(void);

#endif /* PTP_SERVO_H */