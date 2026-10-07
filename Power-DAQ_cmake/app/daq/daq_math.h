/** @file daq_math.h
 * @brief Pure arithmetic shared by firmware and host tests.
 * @ingroup daq
 */
#ifndef DAQ_MATH_H
#define DAQ_MATH_H
#include <stdint.h>
#include "daq_layout.h"
/** @brief Apply precomputed centering and inverted gain to an unshifted ADC sum.
 * @param sum Sum of factor 12-bit conversions, at most 22 bits.
 * @param zero_sum Factor multiplied by the calibrated zero code.
 * @param gain_sum Negative units-per-code divided by factor, computed on restart.
 * @return Signed measurement; positive input deviation is inverted.
 */
static inline float daq_scaled_sum(uint32_t sum, float zero_sum, float gain_sum)
{
  return ((float)sum - zero_sum) * gain_sum;
}
/** @brief Convert one DMA scan frame to packed logical signal columns.
 * @param[in] raw Three pointers to equal two/three-rank DMA scan slices.
 * @param[in] zero Calibrated zero sums, in daq_signal_t order.
 * @param[in] gain Precomputed negative measured-units per accumulated code.
 * @param mode Neutral disabled/backend/MCU, determining six/eight outputs.
 * @param[in,out] previous_neutral Last consecutive VN; updated only in MCU mode.
 * @param[out] values Six/eight tightly packed calibrated columns.
 * @pre Raw slices and output have sufficient capacity. MCU mode requires a
 * valid previous neutral value, primed by the caller before its first output.
 */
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
/** @brief Convert nearby timer ticks to MAC nanoseconds, rounded down.
 * @param ticks Nonnegative distance; production mapping spans under 200 ms.
 * @param addend Fine-update addend, SSINC=20 ns, timer/MAC sourced from HCLK.
 * @return ticks * 20 * addend / 2^32 nanoseconds.
 * @pre Intermediate multiplication fits uint64_t; not a full timer-period conversion.
 */
static inline uint64_t daq_ticks_to_ns(uint32_t ticks, uint32_t addend)
{
  return ((uint64_t)ticks * 20U * addend) >> 32;
}
/** @brief Interpolate nearby sample time across uint32 timer wrap.
 * @param time_ns PTP nanoseconds associated with anchor.
 * @param anchor TIM2 cross-read midpoint.
 * @param sample_tick Sample/window-center TIM2 tick.
 * @param addend Rate constant over the interval; caller checks update overlap.
 * @return Reconstructed time; caller supplies validity separately.
 * @pre Signed distance is below half a timer period, multiplication fits,
 * and a negative delta does not precede time zero.
 */
static inline uint64_t daq_time_at_tick(uint64_t time_ns, uint32_t anchor,
                                       uint32_t sample_tick, uint32_t addend)
{
  int32_t delta = (int32_t)(sample_tick - anchor);
  uint32_t distance = (uint32_t)(delta < 0 ? -(int64_t)delta : delta);
  uint64_t ns = daq_ticks_to_ns(distance, addend);
  return delta < 0 ? time_ns - ns : time_ns + ns;
}
#endif
