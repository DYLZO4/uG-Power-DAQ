#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "daq_math.h"

static void close_to(float actual, float expected)
{
  assert(fabsf(actual - expected) < 0.001f);
}

static void test_rates_and_timestamps(void)
{
  assert(daq_scan_factor(30000, 2) == 26);
  assert(daq_scan_factor(30000, 3) == 17);
  assert(daq_scan_factor(0, 3) == DAQ_MAX_ACCUMULATION);
  assert(daq_scan_factor(UINT32_MAX, 3) == 1);
  assert(daq_raw_scan_ticks(2) == 128);
  assert(daq_raw_scan_ticks(3) == 192);
  assert(daq_scan_center_tick(0, 26, 2, 0, 15) == DAQ_START_TICKS + 1615);
  assert(daq_scan_center_tick(1, 26, 2, 0, 15) -
         daq_scan_center_tick(0, 26, 2, 0, 15) == 3328);
  assert(daq_scan_center_tick(0, 17, 3, 1, 15) -
         daq_scan_center_tick(0, 17, 3, 0, 15) == 64);
  uint64_t index = UINT64_C(1) << 40;
  uint32_t expected = (uint32_t)(DAQ_START_TICKS + index * 17 * 192 + 128 + 1536 + 15);
  assert(daq_scan_center_tick(index, 17, 3, 2, 15) == expected);
  assert(daq_time_at_tick(1000000000, UINT32_MAX - 9, 10, UINT32_C(1) << 31) == 1000000200);
}

/* Linear signals have an exact interpolation oracle. DMA boundaries intentionally cut across
 * averaging groups; the unused ninth result is deliberately unlike any useful signal. */
static void test_stream(daq_neutral_mode_t mode, unsigned accumulation, bool batch)
{
  daq_decimator_t d = {0};
  float zero[8] = {0}, gain[8], out[8];
  for (unsigned i = 0; i < 8; ++i) gain[i] = 1.0f / accumulation;
  unsigned outputs = 0;
  unsigned ranks = daq_scan_ranks(mode);
  for (unsigned block = 0; block < 3; ++block) {
    uint32_t raw[3][DAQ_DMA_SCANS * DAQ_MAX_RANKS];
    for (unsigned local = 0; local < DAQ_DMA_SCANS; ++local) {
      unsigned scan = block * DAQ_DMA_SCANS + local;
      for (unsigned adc = 0; adc < 3; ++adc) {
        raw[adc][local * ranks] = 100 + 10 * adc + ranks * scan;
        raw[adc][local * ranks + 1] = 201 + 10 * adc + ranks * scan;
        if (ranks == 3) raw[adc][local * ranks + 2] = 999999;
      }
      if (ranks == 3) {
        raw[0][local * ranks + 2] = 302 + ranks * scan;
        raw[2][local * ranks + 2] = 52 + ranks * scan;
      }
    }
    for (unsigned local = 0; local < DAQ_DMA_SCANS;) {
      const uint32_t *r[3] = {raw[0] + local * ranks, raw[1] + local * ranks, raw[2] + local * ranks};
      bool ready;
      if (batch) {
        local += daq_accumulate_scans(&d, r, mode, (uint16_t)accumulation, DAQ_DMA_SCANS - local, &ready);
      } else {
        ready = daq_accumulate_scan(&d, r, mode, (uint16_t)accumulation); ++local;
      }
      if (!ready) continue;
      daq_convert_frame(&d, zero, gain, mode, out);
      float first_scan = (mode == DAQ_NEUTRAL_MCU ? 1.0f : 0.0f) + outputs * accumulation;
      float center = first_scan + (accumulation - 1.0f) / 2.0f;
      for (unsigned phase = 0; phase < 3; ++phase) {
        close_to(out[phase], mode == DAQ_NEUTRAL_MCU ? 50.0f + 10 * phase :
                 100.0f + 10 * phase + ranks * center);
        close_to(out[phase + 3], 201.0f + 10 * phase + ranks * center);
      }
      if (mode != DAQ_NEUTRAL_DISABLED) {
        close_to(out[DAQ_VN], 52.0f + ranks * center);
        close_to(out[DAQ_IN], 302.0f + ranks * center);
      }
      ++outputs;
    }
  }
  unsigned useful = 3 * DAQ_DMA_SCANS - (mode == DAQ_NEUTRAL_MCU ? 1 : 0);
  assert(outputs == useful / accumulation);
  assert(d.count == useful % accumulation);
}

static void test_full_scale(void)
{
  daq_decimator_t d = {0};
  uint32_t raw[3][3] = {{4095,4095,4095},{4095,4095,4095},{4095,4095,4095}};
  const uint32_t *r[3] = {raw[0], raw[1], raw[2]};
  float zero[8], gain[8], out[8];
  for (unsigned i = 0; i < 8; ++i) { zero[i] = 2048.0f * DAQ_MAX_ACCUMULATION; gain[i] = -1.0f / DAQ_MAX_ACCUMULATION; }
  for (unsigned i = 0; i <= DAQ_MAX_ACCUMULATION; ++i)
    assert(daq_accumulate_scan(&d, r, DAQ_NEUTRAL_MCU, DAQ_MAX_ACCUMULATION) == (i == DAQ_MAX_ACCUMULATION));
  assert(d.sum[DAQ_VN] == 4095 * DAQ_MAX_ACCUMULATION);
  assert(d.neutral_at_phase_x3 == 3 * 4095 * DAQ_MAX_ACCUMULATION);
  daq_convert_frame(&d, zero, gain, DAQ_NEUTRAL_MCU, out);
  close_to(out[DAQ_VA], 0); close_to(out[DAQ_VB], 0); close_to(out[DAQ_VC], 0);
  close_to(out[DAQ_IA], -2047); close_to(out[DAQ_VN], -2047);
}

int main(void)
{
  test_rates_and_timestamps();
  for (unsigned batch = 0; batch < 2; ++batch) {
    test_stream(DAQ_NEUTRAL_DISABLED, 26, batch != 0);
    test_stream(DAQ_NEUTRAL_BACKEND, 17, batch != 0);
    test_stream(DAQ_NEUTRAL_MCU, 17, batch != 0);
    test_stream(DAQ_NEUTRAL_DISABLED, 1, batch != 0);
    test_stream(DAQ_NEUTRAL_MCU, 1, batch != 0);
    test_stream(DAQ_NEUTRAL_MCU, 511, batch != 0);
  }
  test_full_scale();
  puts("DAQ continuous-scan, decimation, neutral alignment and timing tests passed");
  return 0;
}
