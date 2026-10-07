#ifndef ETH_PTP_H
#define ETH_PTP_H
#include <stdint.h>

void ptp_core_init(void);
void ptp_read_time(uint32_t *seconds, uint32_t *nanoseconds);
void ptp_print_time_of_day(void);
void ptp_step_time(int64_t offset_ns);
void ptp_set_addend(uint32_t addend);
uint32_t ptp_get_nominal_addend(void);

/* 1 PPS on PB5 (ETH1_PPS_OUT), rising edge on each whole PTP second */
void ptp_pps_start(void);

#endif