/**
 * @file daq_layout.h
 * @brief Shield scan layout and timing arithmetic.
 *
 * Kept free of hardware access so host tests can use it.
 */
#ifndef DAQ_LAYOUT_H
#define DAQ_LAYOUT_H
#include <stdint.h>
#define DAQ_ADC_COUNT 3U          /**< ADC1..ADC3, scanning in parallel */
#define DAQ_CHANNELS 8U           /**< Signals with neutral; six without */
#define DAQ_MAX_RANKS 3U          /**< Max conversions per ADC scan */
#ifndef DAQ_TIMER_HZ
/**
 * @brief HCLK, which clocks TIM1/TIM2 and the PTP counter; start_capture() checks it.
 *
 * All timing below scales from this.
 */
#define DAQ_TIMER_HZ 100000000U
#endif
#define DAQ_CONVERSION_TICKS 64U  /**< Ticks per conversion: 3 sample + 13 SAR ADC clocks at HCLK/4 */
#define DAQ_START_TICKS 256U      /**< One shared trigger, then the ADCs scan continuously */
#define DAQ_DMA_SCANS 256U        /**< Complete raw scans per DMA block, independent of decimation */
#define DAQ_MAX_ACCUMULATION 1020U  /**< Max successive scans averaged per output frame */
#define DAQ_RAW_HZ (DAQ_TIMER_HZ / DAQ_CONVERSION_TICKS) /**< Conversions/s per ADC: 1.5625 MHz at 100 MHz */
/** @brief Wire column order. Currents are conductor currents, never neutral-subtracted. */
typedef enum {
  DAQ_VA,  /**< Phase A voltage */
  DAQ_VB,  /**< Phase B voltage */
  DAQ_VC,  /**< Phase C voltage */
  DAQ_IA,  /**< Phase A current */
  DAQ_IB,  /**< Phase B current */
  DAQ_IC,  /**< Phase C current */
  DAQ_VN,  /**< Neutral voltage */
  DAQ_IN   /**< Neutral current */
} daq_signal_t;
/** @brief How the neutral is sampled and used. */
typedef enum {
  DAQ_NEUTRAL_DISABLED = 0, /**< VA/VB/VC to earth and IA/IB/IC: six columns */
  DAQ_NEUTRAL_BACKEND = 1,  /**< Also raw VN/IN; the receiver subtracts */
  DAQ_NEUTRAL_MCU = 2       /**< Subtract interpolated VN from the phases here; still send raw VN/IN */
} daq_neutral_mode_t;
/**
 * @brief Signal sampled by an ADC in a given scan slot.
 *
 * ADC2's third slot repeats IB only so all three sequences have the same length; that result is
 * discarded.
 *
 * @param adc_index ADC, 0..2.
 * @param rank      Slot in the scan, 0..2.
 * @return The daq_signal_t sampled there.
 */
static inline unsigned daq_slot_signal(unsigned adc_index, unsigned rank)
{
  static const uint8_t slots[3][3] = {
    {DAQ_VA, DAQ_IA, DAQ_IN}, {DAQ_VB, DAQ_IB, DAQ_IB}, {DAQ_VC, DAQ_IC, DAQ_VN}
  };
  return slots[adc_index][rank];
}
/**
 * @brief Conversions per ADC scan for a neutral mode.
 * @param mode Neutral mode.
 * @return 2 without neutral, 3 with.
 */
static inline unsigned daq_scan_ranks(daq_neutral_mode_t mode)
{
  return mode == DAQ_NEUTRAL_DISABLED ? 2U : 3U;
}
/**
 * @brief Length of one raw scan.
 * @param ranks Conversions per scan.
 * @return Scan length in timer ticks.
 */
static inline uint32_t daq_raw_scan_ticks(unsigned ranks)
{
  return ranks * DAQ_CONVERSION_TICKS;
}
/**
 * @brief Successive complete scans averaged per output frame for the rate nearest @p target_hz.
 *
 * Ties pick the shorter period.
 *
 * @param target_hz Desired frame rate; 0 gives the maximum accumulation.
 * @param ranks     Conversions per scan.
 * @return Accumulation, 1..DAQ_MAX_ACCUMULATION.
 */
static inline uint16_t daq_scan_factor(uint32_t target_hz, unsigned ranks)
{
  if (!target_hz) return DAQ_MAX_ACCUMULATION;
  uint64_t rate = (uint64_t)target_hz * ranks;
  uint32_t n = (uint32_t)(DAQ_RAW_HZ / rate);
  if (n < 1) return 1;
  if (n >= DAQ_MAX_ACCUMULATION) return DAQ_MAX_ACCUMULATION;
  uint64_t a = (DAQ_RAW_HZ - rate * n) * (n + 1U);
  uint64_t b = (rate * (n + 1U) - DAQ_RAW_HZ) * n;
  return (uint16_t)(a <= b ? n : n + 1U);
}
/**
 * @brief TIM2 tick (relative to the capture origin, mod 2^32) of the first conversion in a slot.
 *
 * Add one raw scan in MCU neutral mode (history warmup).
 *
 * @param index        Output frame index (counts averaged frames).
 * @param accumulation Scans averaged per frame.
 * @param ranks        Conversions per scan.
 * @param rank         Slot within the scan.
 * @param aperture     Trigger-to-sampling delay, ticks.
 * @return Tick of that frame's first conversion in @p rank.
 */
static inline uint32_t daq_scan_first_tick(uint64_t index, uint16_t accumulation,
                                         unsigned ranks, unsigned rank, int32_t aperture)
{
  return DAQ_START_TICKS + (uint32_t)((index * accumulation * ranks + rank) * DAQ_CONVERSION_TICKS) +
         (uint32_t)aperture;
}
/**
 * @brief Centre of the successive same-channel samples contributing to an averaged frame.
 *
 * Parameters as for daq_scan_first_tick().
 *
 * @param index        Output frame index.
 * @param accumulation Scans averaged per frame.
 * @param ranks        Conversions per scan.
 * @param rank         Slot within the scan.
 * @param aperture     Trigger-to-sampling delay, ticks.
 * @return Tick at the centre of the averaged samples, relative to the capture origin.
 */
static inline uint32_t daq_scan_center_tick(uint64_t index, uint16_t accumulation,
                                          unsigned ranks, unsigned rank, int32_t aperture)
{
  return daq_scan_first_tick(index, accumulation, ranks, rank, aperture) +
         (accumulation - 1U) * daq_raw_scan_ticks(ranks) / 2U;
}
#endif
