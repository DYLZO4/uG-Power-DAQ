/**
 * @file eth_ptp.h
 * @brief Driver for the ETH1 MAC's IEEE 1588 system time: init, read, step, rate, snapshot and PPS.
 */
#ifndef ETH_PTP_H
#define ETH_PTP_H
#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialises the PTP timestamping core (RM0522 p.2239) and starts the clock from 0.
 *
 * Enables timestamping of all RX frames in digital-rollover format, adds perfect-filter entries
 * for the PTP and peer-delay multicast MACs, programs the nominal addend and configures the PPS
 * pin. Leaves timestamping disabled if the PTP kernel clock is below 50 MHz.
 *
 * Must run before the scheduler starts.
 */
void ptp_core_init(void);

/**
 * @brief Reads the current PTP system time, retrying if the seconds roll over mid-read.
 *
 * PTP seconds are TAI.
 *
 * @param[out] seconds     Seconds part.
 * @param[out] nanoseconds Nanoseconds part.
 */
void ptp_read_time(uint32_t *seconds, uint32_t *nanoseconds);

/**
 * @brief Prints the PTP time as HH:MM:SS.ns for debugging.
 *
 * PTP seconds are TAI (~37 s ahead of UTC).
 */
void ptp_print_time_of_day(void);

/**
 * @brief Steps the hardware clock by @p offset_ns. One-shot coarse correction.
 *
 * Starts a new clock epoch. The PPS train doesn't follow a step, so call ptp_pps_start() again.
 *
 * @param offset_ns Amount to add to the clock, in ns; can be negative.
 * @return False if the clock isn't initialised or the hardware never acknowledged the update
 *         (counted in g_ptp_update_timeouts).
 */
bool ptp_step_time(int64_t offset_ns);

/**
 * @brief Sets the fine-correction addend, i.e. the clock rate.
 *
 * Setting the current value again is a no-op and keeps the DAQ's time mapping valid.
 *
 * @param addend New addend; nonzero.
 * @return False if the clock isn't initialised, @p addend is 0, or the hardware never
 *         acknowledged the update (counted in g_ptp_update_timeouts).
 */
bool ptp_set_addend(uint32_t addend);

/**
 * @brief Addend for the nominal rate at the current PTP kernel clock.
 * @return The nominal addend, or 0 if ptp_core_init() rejected the clock.
 */
uint32_t ptp_get_nominal_addend(void);

/** @brief Number of register updates the hardware never acknowledged. */
extern uint32_t g_ptp_update_timeouts;

/**
 * @brief A coherent read of the PTP clock plus what's needed to map TIM2 ticks onto it.
 *
 * TIM2 and the PTP counter both run from HCLK: one TIM2 tick = 20 ns * addend / 2^32 of PTP time.
 */
typedef struct {
  uint64_t time_ns;            /**< PTP time at the snapshot */
  uint32_t addend;             /**< Addend in effect since the last change */
  uint32_t epoch;              /**< +1 per init/step; don't interpolate across a change */
  uint32_t changed_timer_tick; /**< TIM2->CNT when the last rate/phase change completed */
  uint32_t change_age_ms;      /**< Time since then, to resolve TIM2 wrap on old markers */
} ptp_clock_snapshot_t;

/**
 * @brief Takes a snapshot of the PTP clock and its last rate/phase change.
 *
 * Bounded (at most three register reads), so it can be called from a critical section.
 *
 * @param[out] snapshot Filled in even when the result is false.
 * @return False if not initialised, mid-update, or the read wasn't coherent. True doesn't mean locked.
 */
bool ptp_clock_snapshot(ptp_clock_snapshot_t *snapshot);

/** @brief Call after TIM2 is restarted from 0 so older change markers aren't compared against it. */
void ptp_capture_restarted(void);

/**
 * @brief Starts a 1 PPS output on PB5 (ETH1_PPS_OUT), rising edge on each whole PTP second.
 *
 * Arms a pulse train (100 ms high) starting on a whole second 2 s from now. The train counts ticks
 * and doesn't follow a step of the system time, so call this again after every ptp_step_time().
 */
void ptp_pps_start(void);

#endif
