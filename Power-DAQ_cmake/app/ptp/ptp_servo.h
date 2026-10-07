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
  int64_t last_offset_ns;      /* most recent measurement, for diagnostics */
  uint32_t lock_count;         /* consecutive PI-loop offsets inside PTP_SERVO_LOCK_THRESHOLD_NS */
  TickType_t last_feed_tick;   /* RTOS tick of the last feed, for staleness */
} ptp_servo_t;

extern ptp_servo_t g_ptp_servo;

/* Call once at startup, after ptp_core_init() has programmed the nominal addend */
void ptp_servo_init(void);

/* Feeds a new offset measurement (ns) into the servo. master_time_ns is the master's
 * timestamp (t1) of the same Sync, used as the time base for the frequency estimate. */
void ptp_servo_feed(int64_t offset_ns, int64_t master_time_ns);

/* True when the PI loop is running, the last PTP_SERVO_LOCK_COUNT offsets were all within
 * PTP_SERVO_LOCK_THRESHOLD_NS, and a Sync arrived in the last PTP_SERVO_STALE_MS.
 * Used to flag DAQ timestamps as trustworthy; not used by the loop itself. */
bool ptp_servo_is_locked(void);

#endif /* PTP_SERVO_H */