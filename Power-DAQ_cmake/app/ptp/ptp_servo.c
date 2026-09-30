#include "ptp_servo.h"
#include "eth_ptp.h"
#include <stdio.h>
#include "ptp_protocol.h"

/* Offsets larger than this step the clock instead of adjusting frequency.
 * Increase: larger errors are slewed out (slow). Decrease: more frequent time jumps. */
#define PTP_SERVO_STEP_THRESHOLD_NS   1000000LL   /* 1 ms */

/* Proportional gain: p_term = -offset_ns * KP_NUM / KP_DEN.
 * Increase: more damping, less oscillation; too high amplifies measurement noise.
 * Decrease: underdamped, oscillates around zero. */
#define PTP_SERVO_KP_NUM   1
#define PTP_SERVO_KP_DEN   10LL

/* Integral gain: each feed adds -offset_ns * KI_NUM / KI_DEN to the accumulator, which
 * cancels steady-state oscillator drift.
 * Increase: drift cancelled faster, more overshoot. Decrease: less overshoot, slower to settle. */
#define PTP_SERVO_KI_NUM   1
#define PTP_SERVO_KI_DEN   1000LL

/* Clamp on the integral (anti-windup) and on the P+I total, ~0.8% of nominal addend.
 * Limits how far a bad measurement can push the addend. */
#define PTP_SERVO_MAX_CORRECTION   ((int32_t)0x01000000)

ptp_servo_t g_ptp_servo;

void ptp_servo_init(void)
{
  g_ptp_servo.locked = false;
  g_ptp_servo.nominal_addend = ptp_get_nominal_addend();
  g_ptp_servo.addend_correction = 0;
  g_ptp_servo.integral_accum = 0;
}

void ptp_servo_feed(int64_t offset_ns)
{
  int64_t abs_offset = (offset_ns < 0) ? -offset_ns : offset_ns;

  if (!g_ptp_servo.locked || (abs_offset > PTP_SERVO_STEP_THRESHOLD_NS))
  {
    /* Coarse correction. If offset grows across steps instead of shrinking, flip this sign. */
    ptp_step_time(-offset_ns);
    ptp_set_addend(g_ptp_servo.nominal_addend);
    g_ptp_servo.addend_correction = 0;
    /* Accumulated error is stale after a step */
    g_ptp_servo.integral_accum = 0;
    g_ptp_servo.locked = true;
    ptp_print_signed_ns("PTP servo: STEP applied, offset was ", offset_ns);
  }
  else
  {
    int32_t p_term = (int32_t)(-(offset_ns) * PTP_SERVO_KP_NUM / PTP_SERVO_KP_DEN);

    g_ptp_servo.integral_accum += -(offset_ns) * PTP_SERVO_KI_NUM / PTP_SERVO_KI_DEN;
    if (g_ptp_servo.integral_accum > PTP_SERVO_MAX_CORRECTION)
    {
      g_ptp_servo.integral_accum = PTP_SERVO_MAX_CORRECTION;
    }
    else if (g_ptp_servo.integral_accum < -PTP_SERVO_MAX_CORRECTION)
    {
      g_ptp_servo.integral_accum = -PTP_SERVO_MAX_CORRECTION;
    }

    int64_t total = (int64_t)p_term + g_ptp_servo.integral_accum;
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
    ptp_print_signed_ns("PTP servo: PI correction, offset=", offset_ns);
    /* newlib-nano printf has no %lld; clamped values fit in long */
    printf("PTP servo: p_term=%ld integral=%ld addend_correction=%ld\r\n",
           (long)p_term, (long)g_ptp_servo.integral_accum, (long)g_ptp_servo.addend_correction);
  }
}