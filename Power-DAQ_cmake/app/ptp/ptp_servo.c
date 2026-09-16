#include "ptp_servo.h"
#include "eth_ptp.h"
#include <stdio.h>
#include "ptp_protocol.h"

/* Above this offset magnitude, step the clock instead of nudging frequency -
 * a P-only frequency correction would take far too long to close a gap this large. */
#define PTP_SERVO_STEP_THRESHOLD_NS   1000000LL   /* 1 ms */

/* Proportional gain for fine correction: addend_delta = -offset_ns * KP_NUM / KP_DEN.
 * Deliberately conservative starting point - unvalidated against real convergence behavior yet.
 * Tighten (increase KP_NUM or decrease KP_DEN) if convergence is too slow;
 * loosen if the addend correction oscillates/overshoots. */
#define PTP_SERVO_KP_NUM   1
#define PTP_SERVO_KP_DEN   1000LL   /* offset_ns / 1e6 -> addend units, roughly 1 tick per ms of error */

/* Clamp to prevent a bad offset measurement from driving the addend to an unstable value */
#define PTP_SERVO_MAX_CORRECTION   ((int32_t)0x01000000)   /* ~1.5% of nominal addend, conservative */

ptp_servo_t g_ptp_servo;

void ptp_servo_init(void)
{
  g_ptp_servo.locked = false;
  g_ptp_servo.nominal_addend = ptp_get_nominal_addend();
  g_ptp_servo.addend_correction = 0;
}

void ptp_servo_feed(int64_t offset_ns)
{
  int64_t abs_offset = (offset_ns < 0) ? -offset_ns : offset_ns;

  if (!g_ptp_servo.locked || (abs_offset > PTP_SERVO_STEP_THRESHOLD_NS))
  {
    /* Coarse correction: step directly. Sign convention: stepping by -offset_ns is intended
     * to correct the local clock toward the master - VERIFY empirically; if offset grows
     * across cycles instead of shrinking, flip this sign. */
    ptp_step_time(-offset_ns);
    ptp_set_addend(g_ptp_servo.nominal_addend);
    g_ptp_servo.addend_correction = 0;
    g_ptp_servo.locked = true;
    ptp_print_signed_ns("PTP servo: STEP applied, offset was ", offset_ns);
  }
  else
  {
    /* Fine correction: nudge addend proportionally to offset */
    int32_t delta = (int32_t)(-(offset_ns) * PTP_SERVO_KP_NUM / PTP_SERVO_KP_DEN);
    g_ptp_servo.addend_correction += delta;

    if (g_ptp_servo.addend_correction > PTP_SERVO_MAX_CORRECTION)
    {
      g_ptp_servo.addend_correction = PTP_SERVO_MAX_CORRECTION;
    }
    else if (g_ptp_servo.addend_correction < -PTP_SERVO_MAX_CORRECTION)
    {
      g_ptp_servo.addend_correction = -PTP_SERVO_MAX_CORRECTION;
    }

    uint32_t new_addend = g_ptp_servo.nominal_addend + (uint32_t)g_ptp_servo.addend_correction;
    ptp_set_addend(new_addend);
    ptp_print_signed_ns("PTP servo: fine correction, offset=", offset_ns);
    printf("PTP servo: addend_correction=%ld\r\n", (long)g_ptp_servo.addend_correction);
  }
}