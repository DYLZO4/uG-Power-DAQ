#ifndef PTP_SERVO_H
#define PTP_SERVO_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
  bool locked;
  uint32_t nominal_addend;
  int32_t addend_correction;   /* accumulated adjustment applied on top of nominal */
} ptp_servo_t;

extern ptp_servo_t g_ptp_servo;

/* Call once at startup, after ptp_core_init() has programmed the nominal addend */
void ptp_servo_init(void);

/* Feed a new offset measurement (nanoseconds) into the servo.
 * Called after each successful offset/delay computation. */
void ptp_servo_feed(int64_t offset_ns);

#endif /* PTP_SERVO_H */