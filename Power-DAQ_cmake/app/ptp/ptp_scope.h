#ifndef PTP_SCOPE_H
#define PTP_SCOPE_H

#include <stdbool.h>

/* Test-only timestamp labels on PA9 / CN10 pin 21, USART1 TX at 1 Mbaud, 8N1.
 * The hardware PPS on PB5 remains the timing reference. Call before the scheduler starts. */
bool ptp_scope_start(void);

#endif
