#ifndef ETH_PTP_H
#define ETH_PTP_H
#include <stdint.h>

void ptp_core_init(void);
void ptp_read_time(uint32_t *seconds, uint32_t *nanoseconds);

#endif