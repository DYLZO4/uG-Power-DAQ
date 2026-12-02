/**
 * @file daq_math.h
 * @brief Scan accumulation, scaling and TIM2-to-PTP time mapping.
 *
 * Pure arithmetic, shared with host tests.
 */
#ifndef DAQ_MATH_H
#define DAQ_MATH_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "daq_layout.h"
/**
 * @brief Scales an accumulated code sum to signal units.
 *
 * @param sum      `accumulation` successive 12-bit same-channel conversions added.
 * @param zero_sum Precomputed per capture: zero code * accumulation.
 * @param gain_sum Precomputed per capture: -units per code / accumulation (negative because the
 *                 shield inverts).
 * @return The averaged value in V or A.
 */
static inline float daq_scaled_sum(uint32_t sum, float zero_sum, float gain_sum)
{
  return ((float)sum - zero_sum) * gain_sum;
}
/** @brief Accumulator for one output frame; persists across DMA blocks. */
typedef struct {
  uint32_t sum[DAQ_CHANNELS];      /**< Code sums, daq_signal_t order */
  uint32_t neutral_at_phase_x3;    /**< Sum of VN interpolated to the phase-voltage times, x3 */
  uint32_t previous_neutral;       /**< Last raw VN code, for interpolation */
  uint16_t count;                  /**< Scans accumulated so far this frame */
  bool have_neutral;               /**< previous_neutral is valid (MCU neutral mode) */
} daq_decimator_t;

/**
 * @brief Consumes up to one averaging group's worth of complete scans from a DMA block.
 *
 * Tight per-ADC loops avoid per-conversion state/packet overhead. Accumulation survives blocks.
 * VN is two raw ranks after V; at V's time it is (2*previous_VN + current_VN)/3. Interpolate
 * before averaging, keeping the weighted code sum exact until scaling. In MCU neutral mode the
 * very first scan only seeds the neutral history.
 *
 * @param d            Accumulator.
 * @param raw          Per-ADC pointers to the first scan to consume.
 * @param mode         Neutral mode.
 * @param accumulation Scans averaged per frame.
 * @param available    Complete scans left at @p raw.
 * @param[out] ready   Set when a frame is complete; read it with daq_convert_frame().
 * @return Number of scans consumed.
 */
static inline unsigned daq_accumulate_scans(daq_decimator_t *d, const uint32_t *const raw[3],
                                           daq_neutral_mode_t mode, uint16_t accumulation,
                                           unsigned available, bool *ready)
{
  *ready = false;
  if (mode == DAQ_NEUTRAL_MCU && !d->have_neutral) {
    d->previous_neutral = raw[2][2]; d->have_neutral = true;
    return 1; /* first raw scan supplies neutral history, not an output sample */
  }
  if (!d->count) {
    memset(d->sum, 0, sizeof(d->sum)); d->neutral_at_phase_x3 = 0;
  }
  unsigned count = accumulation - d->count;
  if (count > available) count = available;
  unsigned ranks = daq_scan_ranks(mode);
  for (unsigned adc = 0; adc < DAQ_ADC_COUNT; ++adc) {
    const uint32_t *r = raw[adc];
    uint32_t v = d->sum[adc], i = d->sum[adc + 3U];
    for (unsigned scan = 0; scan < count; ++scan, r += ranks) {
      v += r[0]; i += r[1];
    }
    d->sum[adc] = v; d->sum[adc + 3U] = i;
  }
  if (mode != DAQ_NEUTRAL_DISABLED) {
    const uint32_t *vn = raw[2], *in = raw[0];
    uint32_t v = d->sum[DAQ_VN], i = d->sum[DAQ_IN];
    if (mode == DAQ_NEUTRAL_MCU) {
      uint32_t previous = d->previous_neutral, aligned = d->neutral_at_phase_x3;
      for (unsigned scan = 0; scan < count; ++scan, vn += 3U, in += 3U) {
        uint32_t current = vn[2];
        v += current; i += in[2]; aligned += 2U * previous + current; previous = current;
      }
      d->previous_neutral = previous; d->neutral_at_phase_x3 = aligned;
    } else {
      for (unsigned scan = 0; scan < count; ++scan, vn += 3U, in += 3U) {
        v += vn[2]; i += in[2];
      }
    }
    d->sum[DAQ_VN] = v; d->sum[DAQ_IN] = i;
  }
  d->count += (uint16_t)count;
  if (d->count == accumulation) { d->count = 0; *ready = true; }
  return count;
}
/**
 * @brief Consumes a single scan; daq_accumulate_scans() with one available.
 * @param d            Accumulator.
 * @param raw          Per-ADC pointers to the scan.
 * @param mode         Neutral mode.
 * @param accumulation Scans averaged per frame.
 * @return True if a frame is complete.
 */
static inline bool daq_accumulate_scan(daq_decimator_t *d, const uint32_t *const raw[3],
                                      daq_neutral_mode_t mode, uint16_t accumulation)
{
  bool ready;
  (void)daq_accumulate_scans(d, raw, mode, accumulation, 1, &ready);
  return ready;
}
/**
 * @brief Scales a completed frame into output values, subtracting the neutral in MCU mode.
 * @param d           Accumulator holding a complete frame.
 * @param zero        Per-channel zero_sum (see daq_scaled_sum()).
 * @param gain        Per-channel gain_sum (see daq_scaled_sum()).
 * @param mode        Neutral mode.
 * @param[out] values 6 or 8 values, daq_signal_t order.
 */
static inline void daq_convert_frame(const daq_decimator_t *d, const float zero[8],
                                     const float gain[8], daq_neutral_mode_t mode, float *values)
{
  unsigned channels = mode == DAQ_NEUTRAL_DISABLED ? 6U : 8U;
  for (unsigned i = 0; i < channels; ++i)
    values[i] = daq_scaled_sum(d->sum[i], zero[i], gain[i]);
  if (mode == DAQ_NEUTRAL_MCU) {
    float neutral = ((float)d->neutral_at_phase_x3 / 3.0f - zero[DAQ_VN]) * gain[DAQ_VN];
    values[DAQ_VA] -= neutral; values[DAQ_VB] -= neutral; values[DAQ_VC] -= neutral;
  }
}
/**
 * @brief Converts HCLK ticks to PTP ns at the given addend.
 *
 * SSINC is 20 ns; TIM2 and the PTP counter share HCLK. Only for short spans: ticks * 20 * addend
 * must fit in 64 bits.
 *
 * @param ticks  Tick count.
 * @param addend PTP addend in effect.
 * @return Duration in PTP ns.
 */
static inline uint64_t daq_ticks_to_ns(uint32_t ticks, uint32_t addend)
{
  return ((uint64_t)ticks * 20U * addend) >> 32;
}
/**
 * @brief PTP time of @p sample_tick, given the PTP time read at TIM2 tick @p anchor.
 *
 * Handles TIM2 wrap as long as the two are within half a timer period; the caller decides whether
 * the addend held constant over the span.
 *
 * @param time_ns     PTP time at @p anchor.
 * @param anchor      TIM2 tick when @p time_ns was read.
 * @param sample_tick TIM2 tick to convert.
 * @param addend      PTP addend in effect.
 * @return PTP time at @p sample_tick, ns.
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
