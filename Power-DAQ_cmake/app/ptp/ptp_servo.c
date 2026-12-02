/**
 * @file ptp_servo.c
 * @brief PI clock servo with a startup frequency estimate; see ptp_servo.h.
 *
 * On the first sample the addend is held at nominal for PTP_SERVO_FREQ_EST_BASELINE_NS of master
 * time to measure the oscillator's frequency error. That estimate pre-loads the integrator, the
 * clock is stepped, and the PI loop takes over. Offsets beyond PTP_SERVO_STEP_THRESHOLD_NS step the
 * clock again.
 */
#include "ptp_servo.h"
#include "eth_ptp.h"
#include <stdio.h>
#include "ptp_protocol.h"
#include "task.h"

/**
 * @brief Offsets larger than this step the clock instead of adjusting frequency (1 ms).
 *
 * Increase: larger errors are slewed out (slow). Decrease: more frequent time jumps.
 */
#define PTP_SERVO_STEP_THRESHOLD_NS   1000000LL

/**
 * @brief Addend the gains were tuned for: 2^31 (100 MHz PTP clock).
 *
 * Gains put both closed-loop poles at ~0.75 for a 1 s Sync interval: Kp = (1-p^2)/g, Ki = (1-p)^2/g,
 * g = 1e9/nominal_addend ns/s per addend unit. Slower poles filter timestamp noise better but lag
 * temperature-driven oscillator drift; 0.75 balances the two.
 * KP/KI below are scaled by nominal_addend/2^31 at runtime, so the poles stay put if the PTP clock
 * frequency changes.
 */
#define PTP_SERVO_TUNED_ADDEND   (1LL << 31)

/** @name Proportional gain
 *  p_term = -offset_ns * KP_NUM / KP_DEN.
 *  Increase: more damping, less oscillation; too high amplifies measurement noise.
 *  Decrease: underdamped, oscillates around zero.
 *  @{ */
#define PTP_SERVO_KP_NUM   15     /**< Kp numerator */
#define PTP_SERVO_KP_DEN   16LL   /**< Kp denominator */
/** @} */

/** @name Integral gain
 *  Each feed adds -offset_ns * KI_NUM / KI_DEN to the accumulator, which cancels steady-state
 *  oscillator drift.
 *  Increase: drift cancelled faster, more overshoot. Decrease: less overshoot, slower to settle.
 *  @{ */
#define PTP_SERVO_KI_NUM   2      /**< Ki numerator */
#define PTP_SERVO_KI_DEN   15LL   /**< Ki denominator; also the integral_accum scale */
/** @} */

/** @name Correction clamps
 *  Clamp on the integral (anti-windup) and on the P+I total, 1/128 (~0.8%) of nominal addend.
 *  Limits how far a bad measurement can push the addend.
 *  @{ */
#define PTP_SERVO_MAX_CORRECTION   ((int32_t)(g_ptp_servo.nominal_addend >> 7))            /**< Addend units */
#define PTP_SERVO_MAX_INTEGRAL     ((int64_t)PTP_SERVO_MAX_CORRECTION * PTP_SERVO_KI_DEN)  /**< integral_accum units */
/** @} */

/**
 * @brief Master-time baseline for the startup frequency estimate (4 s).
 *
 * Estimate error ~ timestamp jitter / baseline.
 * Increase: more accurate pre-load, slower first lock. Decrease: faster lock, larger residual for the PI loop.
 */
#define PTP_SERVO_FREQ_EST_BASELINE_NS   4000000000LL

/** @name Lock detection
 *  For ptp_servo_is_locked() only, not loop control. Steady state through the FS switch is
 *  ~+/-100 ns, so 1 us is clearly tracking yet well under one 30 kHz sample (33 us).
 *  @{ */
#define PTP_SERVO_LOCK_THRESHOLD_NS   1000LL   /**< Max |offset| that counts towards lock */
#define PTP_SERVO_LOCK_COUNT          8u       /**< Consecutive offsets needed */
#define PTP_SERVO_STALE_MS            3000u    /**< Lock is lost if no Sync arrives for this long */
/** @} */

ptp_servo_t g_ptp_servo;
/** @brief Latest update's result; guarded by a critical section. */
static ptp_servo_status_t servo_status;
/** @brief Set by ptp_servo_step() during the current ptp_servo_feed(). */
static bool stepped_this_update;

bool ptp_servo_is_locked(void)
{
  return (g_ptp_servo.state == PTP_SERVO_LOCKED)
      && (g_ptp_servo.lock_count >= PTP_SERVO_LOCK_COUNT)
      && ((xTaskGetTickCount() - g_ptp_servo.last_feed_tick) < pdMS_TO_TICKS(PTP_SERVO_STALE_MS));
}

void ptp_servo_init(void)
{
  g_ptp_servo.state = PTP_SERVO_UNLOCKED;
  g_ptp_servo.nominal_addend = ptp_get_nominal_addend();
  g_ptp_servo.addend_correction = 0;
  g_ptp_servo.integral_accum = 0;
  g_ptp_servo.lock_count = 0;
}

/**
 * @brief Steps the clock by -offset_ns and restarts PPS.
 *
 * Keeps the learned frequency (integral) and drops the stale P term.
 *
 * @param offset_ns Measured offset from the master.
 */
static void ptp_servo_step(int64_t offset_ns)
{
  /* Coarse correction. If offset grows across steps instead of shrinking, flip this sign. */
  ptp_step_time(-offset_ns);
  /* Keep the learned frequency (integral); only the P term is stale after a step */
  g_ptp_servo.addend_correction = (int32_t)(g_ptp_servo.integral_accum / PTP_SERVO_KI_DEN);
  ptp_set_addend(g_ptp_servo.nominal_addend + (uint32_t)g_ptp_servo.addend_correction);
  stepped_this_update = true;
  ptp_print_signed_ns("PTP servo: STEP applied, offset was ", offset_ns);
  ptp_pps_start();
}

/**
 * @brief Restarts the frequency estimate from this sample, with the addend back at nominal.
 * @param offset_ns      Offset of the first sample.
 * @param master_time_ns Master time of the first sample.
 */
static void ptp_servo_start_freq_est(int64_t offset_ns, int64_t master_time_ns)
{
  ptp_set_addend(g_ptp_servo.nominal_addend);
  g_ptp_servo.addend_correction = 0;
  g_ptp_servo.integral_accum = 0;
  g_ptp_servo.est_offset_ns = offset_ns;
  g_ptp_servo.est_master_ns = master_time_ns;
  g_ptp_servo.state = PTP_SERVO_FREQ_EST;
}

/**
 * @brief Runs one servo iteration: lock tracking, then the state machine.
 *
 * UNLOCKED starts the frequency estimate. FREQ_EST waits for the baseline, pre-loads the integrator
 * from the measured drift, steps and moves to LOCKED (or restarts the estimate if the result is
 * implausible). LOCKED steps on large offsets and otherwise runs the PI loop.
 *
 * @param offset_ns      Measured offset from the master.
 * @param master_time_ns Master's t1 for the same Sync.
 */
static void ptp_servo_update(int64_t offset_ns, int64_t master_time_ns)
{
  int64_t abs_offset = (offset_ns < 0) ? -offset_ns : offset_ns;

  g_ptp_servo.last_offset_ns = offset_ns;
  g_ptp_servo.last_feed_tick = xTaskGetTickCount();
  if ((g_ptp_servo.state == PTP_SERVO_LOCKED) && (abs_offset < PTP_SERVO_LOCK_THRESHOLD_NS))
  {
    if (g_ptp_servo.lock_count < PTP_SERVO_LOCK_COUNT)
    {
      g_ptp_servo.lock_count++;
    }
  }
  else
  {
    g_ptp_servo.lock_count = 0;
  }

  if (g_ptp_servo.state == PTP_SERVO_UNLOCKED)
  {
    ptp_servo_start_freq_est(offset_ns, master_time_ns);
    printf("PTP servo: measuring frequency offset\r\n");
  }
  else if (g_ptp_servo.state == PTP_SERVO_FREQ_EST)
  {
    int64_t elapsed_ns = master_time_ns - g_ptp_servo.est_master_ns;
    if (elapsed_ns <= 0)
    {
      /* Master time went backwards (new master or master stepped) - start over */
      ptp_servo_start_freq_est(offset_ns, master_time_ns);
      return;
    }
    if (elapsed_ns < PTP_SERVO_FREQ_EST_BASELINE_NS)
    {
      return;
    }

    /* Offset drift rate with the addend at nominal is the oscillator's fractional frequency error;
     * cancelling it needs addend_correction = -drift * nominal_addend */
    int64_t drift_ns = offset_ns - g_ptp_servo.est_offset_ns;
    int64_t abs_drift = (drift_ns < 0) ? -drift_ns : drift_ns;
    int64_t correction = 0;
    /* Range check before multiplying so a master jump can't overflow; 1/128 ~ the 0.8% clamp */
    bool plausible = (elapsed_ns <= 4 * PTP_SERVO_FREQ_EST_BASELINE_NS) && (abs_drift <= elapsed_ns / 128);
    if (plausible)
    {
      correction = -(drift_ns * (int64_t)g_ptp_servo.nominal_addend) / elapsed_ns;
    }
    if (!plausible || (correction > PTP_SERVO_MAX_CORRECTION) || (correction < -PTP_SERVO_MAX_CORRECTION))
    {
      /* Implausible (e.g. master stepped mid-estimate) - start over */
      printf("PTP servo: frequency estimate out of range, retrying\r\n");
      ptp_servo_start_freq_est(offset_ns, master_time_ns);
      return;
    }

    /* drift_ns per elapsed_ns, in ppb (newlib-nano printf has no %lld) */
    printf("PTP servo: frequency offset = %ld ppb, pre-loading integral=%ld\r\n",
           (long)((drift_ns * 1000000000LL) / elapsed_ns), (long)correction);
    g_ptp_servo.integral_accum = correction * PTP_SERVO_KI_DEN;
    ptp_servo_step(offset_ns);
    g_ptp_servo.state = PTP_SERVO_LOCKED;
  }
  else if (abs_offset > PTP_SERVO_STEP_THRESHOLD_NS)
  {
    ptp_servo_step(offset_ns);
  }
  else
  {
    /* |offset| <= step threshold (1e6) here, so offset * gain * nominal_addend fits in int64 */
    int64_t nominal = (int64_t)g_ptp_servo.nominal_addend;
    int32_t p_term = (int32_t)(-(offset_ns) * PTP_SERVO_KP_NUM * nominal
                               / (PTP_SERVO_KP_DEN * PTP_SERVO_TUNED_ADDEND));

    g_ptp_servo.integral_accum += -(offset_ns) * PTP_SERVO_KI_NUM * nominal / PTP_SERVO_TUNED_ADDEND;
    if (g_ptp_servo.integral_accum > PTP_SERVO_MAX_INTEGRAL)
    {
      g_ptp_servo.integral_accum = PTP_SERVO_MAX_INTEGRAL;
    }
    else if (g_ptp_servo.integral_accum < -PTP_SERVO_MAX_INTEGRAL)
    {
      g_ptp_servo.integral_accum = -PTP_SERVO_MAX_INTEGRAL;
    }

    int64_t total = (int64_t)p_term + (g_ptp_servo.integral_accum / PTP_SERVO_KI_DEN);
    if (total > PTP_SERVO_MAX_CORRECTION)
    {
      total = PTP_SERVO_MAX_CORRECTION;
    }
    else if (total < -PTP_SERVO_MAX_CORRECTION)
    {
      total = -PTP_SERVO_MAX_CORRECTION;
    }
    g_ptp_servo.addend_correction = (int32_t)total;

    uint32_t new_addend = g_ptp_servo.nominal_addend + (uint32_t)g_ptp_servo.addend_correction;
    ptp_set_addend(new_addend);
    /* newlib-nano printf has no %lld; clamped values fit in long */
    PTP_TRACE("PTP servo: p_term=%ld integral=%ld addend_correction=%ld\r\n",
           (long)p_term, (long)(g_ptp_servo.integral_accum / PTP_SERVO_KI_DEN), (long)g_ptp_servo.addend_correction);
  }
}

void ptp_servo_feed(int64_t offset_ns, int64_t master_time_ns, int64_t path_delay_ns)
{
  stepped_this_update = false;
  ptp_servo_update(offset_ns, master_time_ns);

  ptp_servo_status_t next;
  next.master_time_ns = master_time_ns;
  next.offset_ns = offset_ns;
  next.path_delay_ns = path_delay_ns;
  next.freq_ppb = (int32_t)(((int64_t)g_ptp_servo.addend_correction * 1000000000LL)
                            / (int64_t)g_ptp_servo.nominal_addend);
  next.state = (uint8_t)g_ptp_servo.state;
  next.locked = ptp_servo_is_locked();
  next.stepped = stepped_this_update;
  taskENTER_CRITICAL();
  next.seq = servo_status.seq + 1u;
  servo_status = next;
  taskEXIT_CRITICAL();
}

bool ptp_servo_status(ptp_servo_status_t *out)
{
  taskENTER_CRITICAL();
  *out = servo_status;
  taskEXIT_CRITICAL();
  return out->seq != 0u;
}
