/**
 * @file ptp_servo.h
 * @brief PI clock servo: frequency pre-load, step on large offsets, and lock detection.
 */
#ifndef PTP_SERVO_H
#define PTP_SERVO_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"

/** @brief Servo state. */
typedef enum {
  PTP_SERVO_UNLOCKED = 0,   /**< No sample yet */
  PTP_SERVO_FREQ_EST,       /**< Addend held at nominal, measuring oscillator drift */
  PTP_SERVO_LOCKED,         /**< Integrator pre-loaded, PI loop running */
} ptp_servo_state_t;

/** @brief Servo state and loop variables. */
typedef struct {
  ptp_servo_state_t state;     /**< Current state */
  int64_t est_offset_ns;       /**< First sample of the frequency estimate */
  int64_t est_master_ns;       /**< Master time of that first sample */
  uint32_t nominal_addend;     /**< Addend for the nominal rate, from ptp_get_nominal_addend() */
  int32_t addend_correction;   /**< P + I, clamped, applied on top of nominal */
  int64_t integral_accum;      /**< Addend units x PTP_SERVO_KI_DEN, so sub-unit steps aren't truncated */
  int64_t last_offset_ns;      /**< Most recent offset fed in */
  uint32_t lock_count;         /**< Consecutive PI-loop offsets inside PTP_SERVO_LOCK_THRESHOLD_NS */
  TickType_t last_feed_tick;   /**< RTOS tick of the last feed, for staleness */
} ptp_servo_t;

/** @brief The servo instance. */
extern ptp_servo_t g_ptp_servo;

/** @brief Result of the latest servo update, for publishing. Copied out with ptp_servo_status(). */
typedef struct {
  uint32_t seq;               /**< +1 per update; 0 until the first Sync is measured */
  int64_t master_time_ns;     /**< Master's t1 for that Sync, PTP time (TAI) */
  int64_t offset_ns;          /**< Measured offset from the master */
  int64_t path_delay_ns;      /**< Mean path delay used for it */
  int32_t freq_ppb;           /**< Frequency correction applied, relative to the nominal addend */
  uint8_t state;              /**< ptp_servo_state_t after the update */
  bool locked;                /**< ptp_servo_is_locked() after the update */
  bool stepped;               /**< The update stepped the clock */
} ptp_servo_status_t;

/** @brief Resets the servo. Call once at startup, after ptp_core_init() has programmed the nominal addend. */
void ptp_servo_init(void);

/**
 * @brief Feeds a new offset measurement into the servo and records the result for ptp_servo_status().
 *
 * @param offset_ns      Measured offset from the master, in ns.
 * @param master_time_ns Master's timestamp (t1) of the same Sync, used as the time base for the
 *                       frequency estimate.
 * @param path_delay_ns  Mean path delay used for the offset; only recorded for ptp_servo_status().
 */
void ptp_servo_feed(int64_t offset_ns, int64_t master_time_ns, int64_t path_delay_ns);

/**
 * @brief Copies the latest update's result. Safe from any task.
 * @param[out] out Receives the status.
 * @return False if there hasn't been an update yet.
 */
bool ptp_servo_status(ptp_servo_status_t *out);

/**
 * @brief Whether the clock is locked to the master.
 *
 * Locked means the PI loop is running, the last PTP_SERVO_LOCK_COUNT offsets were within
 * PTP_SERVO_LOCK_THRESHOLD_NS, and a Sync arrived within PTP_SERVO_STALE_MS. Flags DAQ timestamps;
 * the loop doesn't use it.
 *
 * @return True if locked.
 */
bool ptp_servo_is_locked(void);

#endif /* PTP_SERVO_H */
