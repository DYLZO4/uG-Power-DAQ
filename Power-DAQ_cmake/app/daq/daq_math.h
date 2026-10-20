/* Pure arithmetic, shared with host tests */
#ifndef DAQ_MATH_H
#define DAQ_MATH_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "daq_layout.h"
/* sum is `accumulation` successive 12-bit same-channel conversions added. zero_sum and gain_sum
 * are precomputed per capture: zero code * accumulation, and -units per code / accumulation
 * (negative because the shield inverts). */
static inline float daq_scaled_sum(uint32_t sum, float zero_sum, float gain_sum)
{
  return ((float)sum - zero_sum) * gain_sum;
}
typedef struct {
  uint32_t sum[DAQ_CHANNELS];
  uint32_t neutral_at_phase_x3;
  uint32_t previous_neutral;
  uint16_t count;
  bool have_neutral;
} daq_decimator_t;

/* Consume up to one averaging group's worth of complete scans from a DMA block.
 * Tight per-ADC loops avoid per-conversion state/packet overhead. Accumulation survives blocks.
 * VN is two raw ranks after V; at V's time it is (2*previous_VN + current_VN)/3.
 * Interpolate before averaging, keeping the weighted code sum exact until scaling. */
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
static inline bool daq_accumulate_scan(daq_decimator_t *d, const uint32_t *const raw[3],
                                      daq_neutral_mode_t mode, uint16_t accumulation)
{
  bool ready;
  (void)daq_accumulate_scans(d, raw, mode, accumulation, 1, &ready);
  return ready;
}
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
