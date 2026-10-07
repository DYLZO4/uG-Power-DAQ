#ifndef ETH_PTP_H
#define ETH_PTP_H
#include <stdint.h>
#include <stdbool.h>

void ptp_core_init(void);
void ptp_read_time(uint32_t *seconds, uint32_t *nanoseconds);
void ptp_print_time_of_day(void);
/* Both return false if the hardware never acknowledged the update (counted in g_ptp_update_timeouts) */
bool ptp_step_time(int64_t offset_ns);
bool ptp_set_addend(uint32_t addend);
/* Addend for nominal rate at the current PTP kernel clock; 0 if ptp_core_init() rejected the clock */
uint32_t ptp_get_nominal_addend(void);

extern uint32_t g_ptp_update_timeouts;

/* 1 PPS on PB5 (ETH1_PPS_OUT), rising edge on each whole PTP second */
void ptp_pps_start(void);

#endif