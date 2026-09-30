#ifndef PTP_SERVO_H
#define PTP_SERVO_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
  bool locked;
  uint32_t nominal_addend;
  int32_t addend_correction;   /* P + I, clamped, applied on top of nominal */
  int64_t integral_accum;      /* addend units */
} ptp_servo_t;

extern ptp_servo_t g_ptp_servo;

/* Call once at startup, after ptp_core_init() has programmed the nominal addend */
void ptp_servo_init(void);

/* Feeds a new offset measurement (ns) into the servo */
void ptp_servo_feed(int64_t offset_ns);

#endif /* PTP_SERVO_H */