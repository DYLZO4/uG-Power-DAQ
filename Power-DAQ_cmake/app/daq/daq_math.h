/* Pure arithmetic, shared with host tests */
#ifndef DAQ_MATH_H
#define DAQ_MATH_H
#include <stdint.h>
#include "daq_layout.h"
/* sum is `accumulation` 12-bit conversions added (no oversampling shift). zero_sum and gain_sum
 * are precomputed per capture: zero code * accumulation, and -units per code / accumulation
 * (negative because the shield inverts). */
static inline float daq_scaled_sum(uint32_t sum, float zero_sum, float gain_sum)
{
  return ((float)sum - zero_sum) * gain_sum;
}
/* One DMA frame (raw[adc][slot]) to packed columns in daq_signal_t order. In MCU neutral mode
 * *previous_neutral must already hold the previous frame's VN; the caller primes it. */
static inline void daq_convert_frame(const uint32_t *const raw[3], const float zero[8],
                                     const float gain[8], daq_neutral_mode_t mode,
                                     float *previous_neutral, float *values)
{
  for (unsigned i = 0; i < 3; ++i) {
    values[i] = daq_scaled_sum(raw[i][0], zero[i], gain[i]);
    values[i + 3U] = daq_scaled_sum(raw[i][1], zero[i + 3U], gain[i + 3U]);
  }
  if (mode != DAQ_NEUTRAL_DISABLED) {
    values[DAQ_VN] = daq_scaled_sum(raw[2][2], zero[DAQ_VN], gain[DAQ_VN]);
    values[DAQ_IN] = daq_scaled_sum(raw[0][2], zero[DAQ_IN], gain[DAQ_IN]);
    if (mode == DAQ_NEUTRAL_MCU) {
      float neutral = daq_neutral_at_phase(*previous_neutral, values[DAQ_VN]);
      values[DAQ_VA] -= neutral; values[DAQ_VB] -= neutral; values[DAQ_VC] -= neutral;
      *previous_neutral = values[DAQ_VN];
    }
  }
}
/* HCLK ticks to PTP ns at the given addend (SSINC 20 ns; TIM2 and the PTP counter share HCLK).
 * Only for short spans: ticks * 20 * addend must fit in 64 bits. */
static inline uint64_t daq_ticks_to_ns(uint32_t ticks, uint32_t addend)
{
  return ((uint64_t)ticks * 20U * addend) >> 32;
}
/* PTP time of sample_tick, given the PTP time read at TIM2 tick `anchor`. Handles TIM2 wrap as
 * long as the two are within half a timer period; the caller decides whether the addend held
 * constant over the span. */
static inline uint64_t daq_time_at_tick(uint64_t time_ns, uint32_t anchor,
                                       uint32_t sample_tick, uint32_t addend)
{
  int32_t delta = (int32_t)(sample_tick - anchor);
  uint32_t distance = (uint32_t)(delta < 0 ? -(int64_t)delta : delta);
  uint64_t ns = daq_ticks_to_ns(distance, addend);
  return delta < 0 ? time_ns - ns : time_ns + ns;
}
#endif
