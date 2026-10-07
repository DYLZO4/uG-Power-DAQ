/** @file daq_layout.h
 * @brief Hardware-independent shield scan layout and timing calculations.
 * @ingroup daq
 */
#ifndef DAQ_LAYOUT_H
#define DAQ_LAYOUT_H
#include <stdint.h>
#define DAQ_ADC_COUNT 3U          /**< Physical converters, independent of signal count. */
#define DAQ_CHANNELS 8U           /**< Maximum logical signals; six without neutral. */
#define DAQ_MAX_RANKS 3U          /**< Equal sequence lengths keep all ADC slots aligned. */
/** @brief TIM1/TIM2/HCLK frequency the timing below assumes; start_capture() checks it.
 * @details 100 MHz from the HSE crystal via PSIS, shared with the PTP clock. The fork ran at
 * 144 MHz HSIS (internal RC); everything below scales from this one value. */
#ifndef DAQ_TIMER_HZ
#define DAQ_TIMER_HZ 100000000U
#endif
#define DAQ_CONVERSION_TICKS 64U  /**< (3 sample + 13 SAR) ADC clocks, HCLK/4. */
#define DAQ_GUARD_CONVERSIONS 4U  /**< Trigger/oversampler/DMA settling margin per slot. */
#define DAQ_MAX_ACCUMULATION 1020U /**< Leaves guard inside TIM1's 16-bit period. */
#define DAQ_RAW_HZ (DAQ_TIMER_HZ / DAQ_CONVERSION_TICKS) /**< Back-to-back conversions per ADC: 1.5625 MHz at 100 MHz. */
/** @brief Wire column identifiers. Current is conductor current, never neutral-subtracted. */
typedef enum { DAQ_VA, DAQ_VB, DAQ_VC, DAQ_IA, DAQ_IB, DAQ_IC, DAQ_VN, DAQ_IN } daq_signal_t;
/** @brief Select six channels, eight earth-referenced channels, or MCU subtraction. */
typedef enum {
  DAQ_NEUTRAL_DISABLED = 0, /**< VA/VB/VC to earth and IA/IB/IC; six outputs. */
  DAQ_NEUTRAL_BACKEND = 1,  /**< Add raw VN/IN; backend may align/subtract voltage. */
  DAQ_NEUTRAL_MCU = 2       /**< Subtract interpolated VN from phases; also send raw VN/IN. */
} daq_neutral_mode_t;
/** @brief Common slots: three phase voltages, three phase currents, two neutral signals.
 * @param adc_index ADC1/2/3 as 0/1/2.
 * @param rank Zero-based rank, 0..2.
 * @return Signal ID; ADC2 rank 3 repeats IB solely to maintain sequence timing.
 * @pre Indices in range. The dummy IB result is never transmitted.
 */
static inline unsigned daq_slot_signal(unsigned adc_index, unsigned rank)
{
  static const uint8_t slots[3][3] = {
    {DAQ_VA, DAQ_IA, DAQ_IN}, {DAQ_VB, DAQ_IB, DAQ_IB}, {DAQ_VC, DAQ_IC, DAQ_VN}
  };
  return slots[adc_index][rank];
}
/** @brief Slots per complete six/eight-signal frame. */
static inline unsigned daq_scan_ranks(daq_neutral_mode_t mode)
{
  return mode == DAQ_NEUTRAL_DISABLED ? 2U : 3U;
}
/** @brief TIM1 period for one fully accumulated rank, including guard. */
static inline uint32_t daq_rank_ticks(uint16_t accumulation)
{
  return (accumulation + DAQ_GUARD_CONVERSIONS) * DAQ_CONVERSION_TICKS;
}
/** @brief Nearest achievable nominal frame rate; ties choose the shorter period.
 * @param target_hz Desired frames/s, zero selects maximum accumulation.
 * @param ranks Equal ADC sequence length, two or three.
 * @return Hardware accumulation ratio 1..1020, not total frame decimation.
 * @details Frame rate = DAQ_RAW_HZ / (ranks * (ratio + 4)).
 */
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
/** @brief First aperture relative to timer origin, modulo 2^32.
 * @param index Complete frame index (not DMA result index).
 * @param accumulation Hardware samples summed in a rank.
 * @param ranks Sequence length, two or three.
 * @param rank Zero-based slot within a frame.
 * @param aperture Signed measured/estimated trigger-to-aperture ticks.
 */
static inline uint32_t daq_scan_first_tick(uint64_t index, uint16_t accumulation,
                                         unsigned ranks, unsigned rank, int32_t aperture)
{
  return (uint32_t)((index * ranks + rank + 1U) * daq_rank_ticks(accumulation)) + (uint32_t)aperture;
}
/** @brief Center of the back-to-back aperture burst, excluding slot guard. */
static inline uint32_t daq_scan_center_tick(uint64_t index, uint16_t accumulation,
                                          unsigned ranks, unsigned rank, int32_t aperture)
{
  return daq_scan_first_tick(index, accumulation, ranks, rank, aperture) +
         (accumulation - 1U) * (DAQ_CONVERSION_TICKS / 2U);
}
/** @brief Neutral estimate at a phase-voltage center between consecutive neutral centers.
 * @details Neutral is sampled two slots later. The delay fraction is 2/3 of a
 * full three-slot frame. Linear interpolation is approximate for curved signals.
 * @pre previous/current are consecutive, equally calibrated neutral voltage values.
 */
static inline float daq_neutral_at_phase(float previous, float current)
{
  return current + (previous - current) * (2.0f / 3.0f);
}
#endif
