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

/* TIM2 and the PTP counter both run from HCLK: one TIM2 tick = 20 ns * addend / 2^32 of PTP time */
typedef struct {
  uint64_t time_ns;
  uint32_t addend;
  uint32_t epoch;              /* +1 per init/step; don't interpolate across a change */
  uint32_t changed_timer_tick; /* TIM2->CNT when the last rate/phase change completed */
  uint32_t change_age_ms;      /* time since then, to resolve TIM2 wrap on old markers */
} ptp_clock_snapshot_t;

/* False if not initialised, mid-update, or the read wasn't coherent. True doesn't mean locked. */
bool ptp_clock_snapshot(ptp_clock_snapshot_t *snapshot);

/* Call after TIM2 is restarted from 0 so older change markers aren't compared against it */
void ptp_capture_restarted(void);

/* 1 PPS on PB5 (ETH1_PPS_OUT), rising edge on each whole PTP second */
void ptp_pps_start(void);

#endif