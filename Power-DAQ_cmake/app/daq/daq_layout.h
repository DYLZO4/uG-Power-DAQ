/* Shield scan layout and timing arithmetic, kept free of hardware access so host tests can use it */
#ifndef DAQ_LAYOUT_H
#define DAQ_LAYOUT_H
#include <stdint.h>
#define DAQ_ADC_COUNT 3U
#define DAQ_CHANNELS 8U           /* six without neutral */
#define DAQ_MAX_RANKS 3U
/* HCLK, which clocks TIM1/TIM2 and the PTP counter; start_capture() checks it. All timing below
 * scales from this. */
#ifndef DAQ_TIMER_HZ
#define DAQ_TIMER_HZ 100000000U
#endif
#define DAQ_CONVERSION_TICKS 64U  /* 3 sample + 13 SAR ADC clocks at HCLK/4 */
#define DAQ_GUARD_CONVERSIONS 4U  /* trigger/oversampler/DMA settling margin per slot */
#define DAQ_MAX_ACCUMULATION 1020U /* keeps the rank period inside TIM1's 16-bit ARR */
#define DAQ_RAW_HZ (DAQ_TIMER_HZ / DAQ_CONVERSION_TICKS) /* conversions/s per ADC: 1.5625 MHz at 100 MHz */
/* Wire column order. Currents are conductor currents, never neutral-subtracted. */
typedef enum { DAQ_VA, DAQ_VB, DAQ_VC, DAQ_IA, DAQ_IB, DAQ_IC, DAQ_VN, DAQ_IN } daq_signal_t;
typedef enum {
  DAQ_NEUTRAL_DISABLED = 0, /* VA/VB/VC to earth and IA/IB/IC: six columns */
  DAQ_NEUTRAL_BACKEND = 1,  /* also raw VN/IN; the receiver subtracts */
  DAQ_NEUTRAL_MCU = 2       /* subtract interpolated VN from the phases here; still send raw VN/IN */
} daq_neutral_mode_t;
/* Signal sampled by ADC adc_index (0..2) in slot rank (0..2). ADC2's third slot repeats IB only so
 * all three sequences have the same length; that result is discarded. */
static inline unsigned daq_slot_signal(unsigned adc_index, unsigned rank)
{
  static const uint8_t slots[3][3] = {
    {DAQ_VA, DAQ_IA, DAQ_IN}, {DAQ_VB, DAQ_IB, DAQ_IB}, {DAQ_VC, DAQ_IC, DAQ_VN}
  };
  return slots[adc_index][rank];
}
static inline unsigned daq_scan_ranks(daq_neutral_mode_t mode)
{
  return mode == DAQ_NEUTRAL_DISABLED ? 2U : 3U;
}
static inline uint32_t daq_rank_ticks(uint16_t accumulation)
{
  return (accumulation + DAQ_GUARD_CONVERSIONS) * DAQ_CONVERSION_TICKS;
}
/* Accumulation ratio (1..1020) giving the frame rate nearest target_hz; 0 selects the maximum.
 * Frame rate = DAQ_RAW_HZ / (ranks * (ratio + 4)); ties pick the shorter period. */
static inline uint16_t daq_scan_factor(uint32_t target_hz, unsigned ranks)
{
  if (!target_hz) return DAQ_MAX_ACCUMULATION;
  uint64_t rate = (uint64_t)target_hz * ranks;
  uint32_t n = (uint32_t)(DAQ_RAW_HZ / rate);
  if (n <= DAQ_GUARD_CONVERSIONS) return 1;
  if (n >= DAQ_MAX_ACCUMULATION + DAQ_GUARD_CONVERSIONS) return DAQ_MAX_ACCUMULATION;
  uint64_t a = (DAQ_RAW_HZ - rate * n) * (n + 1U);
  uint64_t b = (rate * (n + 1U) - DAQ_RAW_HZ) * n;
  return (uint16_t)((a <= b ? n : n + 1U) - DAQ_GUARD_CONVERSIONS);
}
/* TIM2 tick (relative to the capture origin, mod 2^32) of the first conversion in a slot.
 * index counts frames, not DMA results; aperture is the trigger-to-sampling delay in ticks. */
static inline uint32_t daq_scan_first_tick(uint64_t index, uint16_t accumulation,
                                         unsigned ranks, unsigned rank, int32_t aperture)
{
  return (uint32_t)((index * ranks + rank + 1U) * daq_rank_ticks(accumulation)) + (uint32_t)aperture;
}
/* Centre of the accumulated burst, i.e. the effective sample time of the averaged value */
static inline uint32_t daq_scan_center_tick(uint64_t index, uint16_t accumulation,
                                          unsigned ranks, unsigned rank, int32_t aperture)
{
  return daq_scan_first_tick(index, accumulation, ranks, rank, aperture) +
         (accumulation - 1U) * (DAQ_CONVERSION_TICKS / 2U);
}
/* Neutral voltage at the phase-voltage sample time. VN is sampled two slots after the phases,
 * i.e. 2/3 of a frame later, so interpolate linearly between consecutive VN samples
 * (approximate for curved signals). */
static inline float daq_neutral_at_phase(float previous, float current)
{
  return current + (previous - current) * (2.0f / 3.0f);
}
#endif
