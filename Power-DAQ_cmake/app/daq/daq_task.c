/** @file daq_task.c
 * @brief Hardware acquisition and event-driven processing implementation.
 * @ingroup daq
 * @details DMA owns a ring slot while writing it. All three ADC scan rings must
 * finish a block before the raw queue advertises it. Ownership checks before
 * and after processing prevent publishing a slot reused by DMA. The DAQ task
 * never waits for MQTT; exhaustion drops a block and preserves its index gap.
 */
#include "daq_task.h"
#include "daq_math.h"
#include "stm32c5xx_hal.h"
#include "stm32c5xx_hal_rcc.h"
#include "stm32c5xx_ll_adc.h"
#include "stm32c5xx_ll_dma.h"
#include "stm32c5xx_ll_rcc.h"
#include "stm32c5xx_ll_tim.h"
#include "task.h"
#include "eth_ptp.h"
#include "ptp_servo.h"
#include "eth_stats.h"
#include "mqtt_task.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#define RING_BLOCKS 4U
#define DMA_ERRORS (DMA_CSR_DTEF | DMA_CSR_ULEF | DMA_CSR_USEF)
/** @brief LPDMA full-update node in hardware fetch order; pad gives 32-byte stride.
 * @details 512-byte array alignment keeps every link in one 64 KiB CLBAR window.
 */
typedef struct { uint32_t ctr1, ctr2, cbr1, csar, cdar, cllr, pad[2]; } dma_node_t;
static dma_node_t nodes[3][RING_BLOCKS] __attribute__((aligned(512)));
static uint32_t sums[3][RING_BLOCKS][DAQ_MAX_FRAMES * DAQ_MAX_RANKS] __attribute__((aligned(32)));
static ADC_TypeDef *const adc[3] = {ADC1, ADC2, ADC3};
static DMA_Channel_TypeDef *const dma[3] = {LPDMA1_CH0, LPDMA1_CH1, LPDMA1_CH2};
static const IRQn_Type dma_irq[3] = {LPDMA1_CH0_IRQn, LPDMA1_CH1_IRQn, LPDMA1_CH2_IRQn};
static const uint32_t requests[3] = {0, 1, 79};
static daq_packet_t packets[DAQ_POOL_SIZE];
static QueueHandle_t free_queue, raw_queue, config_queue;
QueueHandle_t g_daq_ready_queue;
static TaskHandle_t processor;
static volatile uint32_t completed[3], consumed, fault_pending;
static daq_config_t active;
static uint32_t config_epoch;
static uint32_t timer_origin, start_uncertainty_ns;
static float zero_sum[DAQ_CHANNELS], gain_sum[DAQ_CHANNELS];
static unsigned scan_ranks, output_channels;
static uint32_t rank_ticks, frame_ticks;
static float previous_neutral;
static uint64_t previous_neutral_index;
static bool previous_neutral_valid;
static uint64_t packet_sequence;
static uint64_t block_sequence_base;
static uint32_t last_block_sequence;
/** @brief Shield rev 1 CN7 mapping; B2 current sensitivity is 50 mV/A before unity inversion. */
#define SHIELD_INPUTS { \
  {GPIOC, 2, 10, 2048.0f, 2.0f}, {GPIOC, 3, 11, 2048.0f, 2.0f}, \
  {GPIOB, 0, 0, 2048.0f, 2.0f}, {GPIOC, 0, 8, 2048.0f, 20.0f}, \
  {GPIOH, 5, 13, 2048.0f, 20.0f}, {GPIOH, 4, 12, 2048.0f, 20.0f}, \
  {GPIOE, 13, 9, 2048.0f, 2.0f}, {GPIOA, 4, 4, 2048.0f, 20.0f} }
/* Aperture: uncalibrated estimate of trigger-to-sampling delay, ~150 ns (the fork's 22 ticks at
 * 144 MHz). Measure TIM2 start phase and ADC aperture on the board. Decimation is filled in by
 * daq_pipeline_init() for ~30 kHz frames, since it depends on DAQ_RAW_HZ. */
#define DAQ_DEFAULT_APERTURE_TICKS ((int32_t)(150ULL * DAQ_TIMER_HZ / 1000000000ULL))
static const daq_config_t shield_defaults = {
  .input = SHIELD_INPUTS, .neutral_mode = DAQ_NEUTRAL_DISABLED,
  .decimation = 1, .frames_per_packet = 64, .reference_volts = 3.3f,
  .aperture_ticks = DAQ_DEFAULT_APERTURE_TICKS, .aperture_uncertainty_ns = 500, .aperture_calibrated = false
};
daq_config_t g_daq_config = {
  .input = SHIELD_INPUTS, .neutral_mode = DAQ_BOOT_NEUTRAL_MODE,
  .decimation = 1, .frames_per_packet = 64, .reference_volts = 3.3f,
  .aperture_ticks = DAQ_DEFAULT_APERTURE_TICKS, .aperture_uncertainty_ns = 500, .aperture_calibrated = false
};
daq_stats_t g_daq_stats;
_Static_assert(offsetof(daq_packet_t, values) == 128, "DAQ2 wire header layout");
_Static_assert(sizeof(daq_packet_t) == 4224, "DAQ2 slot capacity");
uint16_t daq_decimation_for_rate(uint32_t target_hz, daq_neutral_mode_t mode)
{
  return daq_scan_factor(target_hz, daq_scan_ranks(mode));
}
void daq_shield_config(daq_config_t *config, daq_neutral_mode_t mode)
{
  if (!config) return;
  *config = shield_defaults; config->neutral_mode = mode;
  config->decimation = daq_decimation_for_rate(30000, mode);
}
/** @brief Validate GPIO/channel/ADC tuples on the eight shield pins against DS15137.
 * @details ADC1: PC0/PC2/PC3/PA4. ADC2: PC0/PC2/PC3/PH4/PH5/PB0.
 * ADC3: PH4/PH5/PB0/PE13. Other GPIOs require extending this explicit whitelist.
 */
static bool valid_pin(const daq_input_t *p, unsigned instance)
{
  if (p->port == GPIOC && (instance == 0 || instance == 1))
    return (p->pin == 0 && p->channel == 8) || (p->pin == 2 && p->channel == 10) ||
           (p->pin == 3 && p->channel == 11);
  if (p->port == GPIOH && (instance == 1 || instance == 2))
    return (p->pin == 4 && p->channel == 12) || (p->pin == 5 && p->channel == 13);
  if (p->port == GPIOB && p->pin == 0)
    return (instance == 1 && p->channel == 6) || (instance == 2 && p->channel == 0);
  return (instance == 0 && p->port == GPIOA && p->pin == 4 && p->channel == 4) ||
         (instance == 2 && p->port == GPIOE && p->pin == 13 && p->channel == 9);
}
/** @brief Check complete scan/calibration ranges and reject duplicate active pins. */
static bool valid_config(const daq_config_t *c)
{
  if (!c || c->neutral_mode < DAQ_NEUTRAL_DISABLED || c->neutral_mode > DAQ_NEUTRAL_MCU ||
      c->decimation < 1 || c->decimation > DAQ_MAX_ACCUMULATION ||
      c->frames_per_packet < 16 || c->frames_per_packet > DAQ_MAX_FRAMES ||
      !isfinite(c->reference_volts) || c->reference_volts <= 0 ||
      c->aperture_ticks < -1024 || c->aperture_ticks > 1024) return false;
  unsigned channels = c->neutral_mode == DAQ_NEUTRAL_DISABLED ? 6U : 8U;
  static const uint8_t instance[8] = {0, 1, 2, 0, 1, 2, 2, 0};
  for (unsigned i = 0; i < channels; ++i) {
    const daq_input_t *p = &c->input[i];
    if (!valid_pin(p, instance[i]) || !isfinite(p->zero_code) ||
        p->zero_code < 0 || p->zero_code > 4095 || !isfinite(p->units_per_volt)) return false;
    for (unsigned j = 0; j < i; ++j)
      if (p->port == c->input[j].port && p->pin == c->input[j].pin) return false;
  }
  return true;
}
bool daq_pipeline_init(void)
{
  free_queue = xQueueCreate(DAQ_POOL_SIZE, sizeof(daq_packet_t *));
  g_daq_ready_queue = xQueueCreate(DAQ_POOL_SIZE, sizeof(daq_packet_t *));
  raw_queue = xQueueCreate(RING_BLOCKS, sizeof(uint32_t));
  config_queue = xQueueCreate(1, sizeof(daq_config_t));
  if (!free_queue || !g_daq_ready_queue || !raw_queue || !config_queue) return false;
  g_daq_config.decimation = daq_decimation_for_rate(30000, g_daq_config.neutral_mode);
  for (unsigned i = 0; i < DAQ_POOL_SIZE; ++i) {
    daq_packet_t *p = &packets[i]; xQueueSend(free_queue, &p, 0);
  }
  return true;
}
bool daq_request_config(const daq_config_t *c)
{
  if (!valid_config(c) || !config_queue) return false;
  return xQueueOverwrite(config_queue, c) == pdPASS;
}
void daq_packet_release(daq_packet_t *p)
{
  BaseType_t ok = xQueueSend(free_queue, &p, 0); configASSERT(ok == pdPASS);
}
/** @brief Bounded peripheral readiness poll, also bounded if DWT is unavailable.
 * @return True when masked-bit presence matches set; false after 10 ms or 100000 spins.
 */
static bool wait_bits(volatile uint32_t *reg, uint32_t mask, bool set)
{
  uint32_t start = DWT->CYCCNT;
  for (uint32_t spins = 0; spins < 100000U; ++spins) {
    if (((*reg & mask) != 0) == set) return true;
    if ((uint32_t)(DWT->CYCCNT - start) > SystemCoreClock / 100U) return false;
  }
  return false;
}
/** @brief Stop triggers before ADC/DMA; mask completion IRQs and clear pending flags.
 * @return True only after every ADC/DMA channel acknowledges stop.
 * @pre DAQ task owns configuration/recovery. Outstanding processed packets remain valid.
 */
static bool stop_capture(void)
{
  TIM1->CR1 &= ~TIM_CR1_CEN; TIM2->CR1 &= ~TIM_CR1_CEN;
  g_daq_stats.running = 0;
  bool stopped = true;
  for (unsigned i = 0; i < 3; ++i) NVIC_DisableIRQ(dma_irq[i]);
  for (unsigned i = 0; i < 3; ++i) {
    if (adc[i]->CR & ADC_CR_ADSTART) {
      LL_ADC_REG_StopConversion(adc[i]);
      stopped &= wait_bits(&adc[i]->CR, ADC_CR_ADSTART, false);
    }
    LL_DMA_DisableChannel(dma[i]);
    stopped &= wait_bits(&dma[i]->CCR, DMA_CCR_EN, false);
    dma[i]->CFCR = 0x3F00U; NVIC_ClearPendingIRQ(dma_irq[i]);
  }
  xQueueReset(raw_queue);
  return stopped;
}
/** @brief Stop sampling immediately and defer recovery to the notified DAQ task.
 * @param code Latched acquisition fault; 1 DMA, 2 overrun, 3 raw queue exhaustion.
 * @pre DMA ISR at a FreeRTOS syscall-safe interrupt priority.
 */
static void fault_isr(uint32_t code)
{
  TIM1->CR1 &= ~TIM_CR1_CEN; g_daq_stats.fault = code; fault_pending = 1;
  BaseType_t wake = pdFALSE; vTaskNotifyGiveFromISR(processor, &wake); portYIELD_FROM_ISR(wake);
}
/** @brief Account for one block completion and publish its sequence when all ADCs agree.
 * @param ch DMA/ADC array index, 0..2.
 * @details Sticky TC flags cannot count multiple events. TIM2 checks lateness,
 * while signed sequence comparisons remain valid at uint32 block-counter wrap.
 * A conservative ring-distance guard stops capture before unconsumed data is reused.
 */
static void dma_handler(unsigned ch)
{
  uint32_t status = dma[ch]->CSR; dma[ch]->CFCR = status & 0x3F00U;
  if (status & DMA_ERRORS) { ++g_daq_stats.dma_errors; fault_isr(1); return; }
  if (!(status & DMA_CSR_TCF) || fault_pending) return;
  uint32_t seq = completed[ch]++;
  uint32_t block_ticks = active.frames_per_packet * frame_ticks;
  /* Sticky TC cannot count two completions: independently check interrupt lateness. */
  if ((uint32_t)(TIM2->CNT - timer_origin - (seq + 1U) * block_ticks) >= block_ticks ||
      seq - consumed >= RING_BLOCKS - 1U || (adc[ch]->ISR & ADC_ISR_OVR)) {
    ++g_daq_stats.overruns; fault_isr(2); return;
  }
  /* Signed differences remain valid when the 32-bit DMA block counters wrap. */
  if ((int32_t)(completed[0] - (seq + 1U)) >= 0 &&
      (int32_t)(completed[1] - (seq + 1U)) >= 0 &&
      (int32_t)(completed[2] - (seq + 1U)) >= 0) {
    BaseType_t wake = pdFALSE;
    if (xQueueSendFromISR(raw_queue, &seq, &wake) != pdPASS) {
      ++g_daq_stats.overruns; fault_isr(3); return;
    }
    vTaskNotifyGiveFromISR(processor, &wake); portYIELD_FROM_ISR(wake);
  }
}
/** @brief ADC1 complete-scan block interrupt; delegates to the shared bounded handler. */
void LPDMA1_CH0_IRQHandler(void) { dma_handler(0); }
/** @brief ADC2 complete-scan block interrupt. */
void LPDMA1_CH1_IRQHandler(void) { dma_handler(1); }
/** @brief ADC3 complete-scan block interrupt. */
void LPDMA1_CH2_IRQHandler(void) { dma_handler(2); }
/** @brief Configure ADC accumulation/rings and measure the ADSYNC startup phase.
 * @param c Valid complete configuration, copied into active state.
 * @return True if all peripherals are ready and startup observation is unambiguous.
 * @pre Capture stopped, queues initialized, SystemCoreClock == DAQ_TIMER_HZ.
 * @note Caller must stop_capture() on failure to quiesce a partially armed setup.
 */
static bool start_capture(const daq_config_t *c)
{
  /* All tick arithmetic (and TIM2->PTP mapping) assumes HCLK == DAQ_TIMER_HZ */
  if (!valid_config(c) || SystemCoreClock != DAQ_TIMER_HZ) return false;
  active = *c; consumed = fault_pending = 0;
  scan_ranks = daq_scan_ranks(c->neutral_mode);
  output_channels = c->neutral_mode == DAQ_NEUTRAL_DISABLED ? 6U : 8U;
  rank_ticks = daq_rank_ticks(c->decimation); frame_ticks = scan_ranks * rank_ticks;
  previous_neutral_valid = false;
  for (unsigned i = 0; i < output_channels; ++i) {
    zero_sum[i] = c->input[i].zero_code * c->decimation;
    gain_sum[i] = -c->input[i].units_per_volt * c->reference_volts / (4096.0f * c->decimation);
  }
  block_sequence_base = 0; last_block_sequence = 0;
  memset((void *)completed, 0, sizeof(completed)); xQueueReset(raw_queue);
  HAL_RCC_GPIOA_EnableClock(); HAL_RCC_GPIOB_EnableClock(); HAL_RCC_GPIOC_EnableClock();
  HAL_RCC_GPIOD_EnableClock(); HAL_RCC_GPIOE_EnableClock(); HAL_RCC_GPIOF_EnableClock();
  HAL_RCC_GPIOG_EnableClock(); HAL_RCC_GPIOH_EnableClock(); HAL_RCC_LPDMA1_EnableClock();
  LL_RCC_SetADCDACClockSource(LL_RCC_ADCDAC_CLKSOURCE_HCLK);
  LL_RCC_SetADCDACPrescaler(LL_RCC_ADCDAC_PRESCALER_4);
  HAL_RCC_ADC12_EnableClock(); HAL_RCC_ADC3_EnableClock();
  HAL_RCC_TIM1_EnableClock(); HAL_RCC_TIM2_EnableClock();
  /* ST ADSYNC sequence: ADC clocks, timer/ADSYNC, ADC arm, CEN. Clock ratio = 4. */
  TIM1->CR1 = TIM_CR1_ARPE;
  TIM1->CR2 = TIM_CR2_MMS_0 | TIM_CR2_MMS2_1; /* TRGO=CEN; TRGO2=update. */
  TIM1->PSC = 0; TIM1->ARR = rank_ticks - 1U; TIM1->RCR = 0;
  TIM1->EGR = TIM_EGR_UG; TIM1->CNT = 0; TIM1->SR = 0;
  TIM1->CR2 |= TIM_CR2_ADSYNC;
  TIM2->CR1 = 0; TIM2->PSC = 0; TIM2->ARR = UINT32_MAX;
  TIM2->EGR = TIM_EGR_UG; TIM2->CNT = 0; TIM2->SR = 0;
  TIM2->SMCR = 0; /* Independent 32-bit counter on HCLK, the same source as the PTP clock. */
  for (unsigned i = 0; i < 3; ++i) {
    if (adc[i]->CR & ADC_CR_ADEN) {
      LL_ADC_Disable(adc[i]); if (!wait_bits(&adc[i]->CR, ADC_CR_ADEN, false)) return false;
    }
    LL_ADC_DisableDeepPowerDown(adc[i]); LL_ADC_EnableInternalRegulator(adc[i]);
    if (!wait_bits(&adc[i]->ISR, ADC_ISR_LDORDY, true)) return false;
    LL_ADC_StartCalibration(adc[i], LL_ADC_IN_SINGLE_ENDED);
    if (!wait_bits(&adc[i]->CR, ADC_CR_ADCAL, false)) return false;
    adc[i]->CFGR1 = 0; adc[i]->CFGR2 = 0;
    adc[i]->SQR1 = adc[i]->SQR2 = adc[i]->SQR3 = adc[i]->SQR4 = 0;
    adc[i]->PCSEL = 0;
    LL_ADC_SetResolution(adc[i], LL_ADC_RESOLUTION_12B);
    LL_ADC_REG_SetTriggerSource(adc[i], LL_ADC_REG_TRIG_TIM1_TRGO2);
    LL_ADC_REG_SetDataTransferMode(adc[i], LL_ADC_REG_DMA_TRANSFER_UNLIMITED);
    LL_ADC_REG_SetSequencerLength(adc[i], scan_ranks == 2 ? LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS :
                                                        LL_ADC_REG_SEQ_SCAN_ENABLE_3RANKS);
    LL_ADC_REG_SetSequencerDiscont(adc[i], LL_ADC_REG_SEQ_DISCONT_1RANK);
    static const uint32_t ranks[] = {LL_ADC_REG_RANK_1, LL_ADC_REG_RANK_2, LL_ADC_REG_RANK_3};
    for (unsigned rank = 0; rank < scan_ranks; ++rank) {
      const daq_input_t *in = &c->input[daq_slot_signal(i, rank)];
      uint32_t shift = in->pin * 2U;
      in->port->MODER |= 3UL << shift; in->port->PUPDR &= ~(3UL << shift);
      uint32_t channel = LL_ADC_DECIMAL_NB_TO_CHANNEL(in->channel);
      LL_ADC_SetChannelSingleDiff(adc[i], channel, LL_ADC_IN_SINGLE_ENDED);
      LL_ADC_REG_SetSequencerRanks(adc[i], ranks[rank], channel);
      LL_ADC_SetChannelPreselection(adc[i], channel);
      LL_ADC_SetChannelSamplingTime(adc[i], channel, LL_ADC_SAMPLINGTIME_3CYCLES);
    }
    if (c->decimation > 1) {
      LL_ADC_ConfigOverSamplingRatioShift(adc[i], c->decimation, LL_ADC_OVS_SHIFT_NONE);
      /* DISCEN interrupts the sequencer after one accumulated rank. TROVS stays
       * clear: one trigger runs the entire rank burst, not one raw conversion. */
      LL_ADC_SetOverSamplingDiscont(adc[i], LL_ADC_OVS_CONT);
      LL_ADC_SetOverSamplingScope(adc[i], LL_ADC_OVS_REG_CONTINUED);
    }
    for (unsigned j = 0; j < RING_BLOCKS; ++j) {
      dma_node_t *n = &nodes[i][j];
      n->ctr1 = LL_DMA_SRC_DATA_WIDTH_WORD | LL_DMA_DEST_DATA_WIDTH_WORD | DMA_CTR1_DINC;
      n->ctr2 = requests[i] | LL_DMA_LINKEDLIST_XFER_EVENT_BLOCK;
      n->cbr1 = c->frames_per_packet * scan_ranks * sizeof(uint32_t); n->csar = (uint32_t)&adc[i]->DR;
      n->cdar = (uint32_t)sums[i][j];
      n->cllr = ((uint32_t)&nodes[i][(j + 1U) & 3U] & 0xFFFFU) | LL_DMA_UPDATE_ALL;
    }
    dma[i]->CLBAR = (uint32_t)nodes & 0xFFFF0000U;
    dma[i]->CTR1 = nodes[i][0].ctr1; dma[i]->CTR2 = nodes[i][0].ctr2;
    dma[i]->CBR1 = nodes[i][0].cbr1; dma[i]->CSAR = nodes[i][0].csar;
    dma[i]->CDAR = nodes[i][0].cdar; dma[i]->CLLR = nodes[i][0].cllr;
    dma[i]->CCR = DMA_CCR_PRIO | DMA_CCR_TCIE | DMA_CCR_DTEIE | DMA_CCR_ULEIE | DMA_CCR_USEIE;
    NVIC_SetPriority(dma_irq[i], configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_ClearPendingIRQ(dma_irq[i]); NVIC_EnableIRQ(dma_irq[i]); dma[i]->CCR |= DMA_CCR_EN;
    adc[i]->ISR = ADC_ISR_ADRDY | ADC_ISR_OVR; LL_ADC_Enable(adc[i]);
    if (!wait_bits(&adc[i]->ISR, ADC_ISR_ADRDY, true)) return false;
  }
  __DMB();
  for (unsigned i = 0; i < 3; ++i) LL_ADC_REG_StartConversion(adc[i]);
  ++config_epoch;
  /* Measure TIM1's actual start after ADSYNC, rather than assume a fixed internal
   * trigger propagation delay. Interrupt masking covers this bounded initial
   * observation. No per-sample interrupt is used. */
  uint32_t irq_mask = __get_PRIMASK(); __disable_irq();
  TIM2->CR1 |= TIM_CR1_CEN;
  TIM1->CR1 |= TIM_CR1_CEN;
  for (unsigned attempt = 0; attempt < 64 && TIM1->CNT == 0 && TIM2->CNT < 256U; ++attempt) {}
  uint32_t before = TIM2->CNT, phase = TIM1->CNT, after = TIM2->CNT;
  if (!phase || after >= rank_ticks) {
    TIM1->CR1 &= ~TIM_CR1_CEN; __set_PRIMASK(irq_mask); return false;
  }
  timer_origin = before + (after - before) / 2U - phase;
  __set_PRIMASK(irq_mask);
  start_uncertainty_ns = (uint32_t)(((uint64_t)(after - before + 4U) * 1000000000U) / DAQ_TIMER_HZ);
  ptp_capture_restarted();
  g_daq_stats.running = 1; return true;
}
/** @brief Quiesce before arming, or leave capture stopped with fault 4/7.
 * @return True on successful startup; false requires a new configuration request.
 * @details Fault 7 prevents rewriting nodes/registers while ADC/DMA stop is
 * unconfirmed. A later request retries stop first; already processed packets
 * remain independently owned by the ready queue/MQTT task.
 */
static bool apply_capture(const daq_config_t *config)
{
  bool stopped = stop_capture();
  fault_pending = 0;
  if (!stopped) {
    ++g_daq_stats.stop_timeouts; g_daq_stats.fault = 7; return false;
  }
  if (start_capture(config)) return true;
  ++g_daq_stats.config_errors;
  stopped = stop_capture(); fault_pending = 0;
  if (!stopped) ++g_daq_stats.stop_timeouts;
  g_daq_stats.fault = stopped ? 4U : 7U;
  return false;
}
/** @brief Check that no ADC ring has reached/reused the requested slot.
 * @param seq Completed block sequence within this capture generation.
 * @return False on ownership loss, ADC overrun, stopped capture or a pending fault.
 */
static bool block_owned(uint32_t seq)
{
  for (unsigned i = 0; i < 3; ++i)
    if (completed[i] - seq >= RING_BLOCKS || (adc[i]->ISR & ADC_ISR_OVR)) return false;
  return g_daq_stats.running && !fault_pending;
}
/** @brief Claim a pool slot, timestamp/scale a completed DMA block, then enqueue it.
 * @param seq Raw block sequence from the ISR queue.
 * @pre DAQ task only; all three ADC rings completed this scan block.
 * @details Every contributing raw window must follow the last PTP update for TIME_VALID,
 * including previous VN when MCU interpolation is selected. Missing consecutive
 * VN history omits one warmup frame, reflected by first_output_index and frames.
 * Precomputed coefficients fold inversion/normalization into one multiply.
 * Pool exhaustion and ownership loss discard data without blocking the DMA path.
 */
static void process_block(uint32_t seq)
{
  uint32_t start = DWT->CYCCNT; daq_packet_t *p;
  if (seq < last_block_sequence) block_sequence_base += UINT64_C(1) << 32;
  last_block_sequence = seq;
  uint64_t index = (block_sequence_base + seq) * active.frames_per_packet;
  if (!block_owned(seq)) { ++g_daq_stats.overruns; previous_neutral_valid = false; return; }
  if (xQueueReceive(free_queue, &p, 0) != pdPASS) { ++g_daq_stats.queue_drops; return; }
  unsigned slot = seq & 3U;
  bool subtract_neutral = active.neutral_mode == DAQ_NEUTRAL_MCU;
  unsigned first = subtract_neutral && (!previous_neutral_valid || previous_neutral_index + 1U != index) ? 1U : 0U;
  if (first) {
    previous_neutral = daq_scaled_sum(sums[2][slot][2], zero_sum[DAQ_VN], gain_sum[DAQ_VN]);
    ++g_daq_stats.alignment_warmup_frames;
  }
  uint64_t first_index = index + first;
  ptp_clock_snapshot_t clock; uint32_t a, b;
  taskENTER_CRITICAL(); a = TIM2->CNT;
  bool time_ok = ptp_clock_snapshot(&clock); b = TIM2->CNT; taskEXIT_CRITICAL();
  uint32_t ticks = timer_origin + daq_scan_center_tick(first_index, active.decimation, scan_ranks, 0, active.aperture_ticks);
  uint32_t middle = a + (uint32_t)(b - a) / 2U;
  p->magic = 0x32514144U; p->version = 2; p->header_bytes = 128;
  p->sequence = packet_sequence++; p->first_output_index = first_index;
  p->first_time_ns = daq_time_at_tick(clock.time_ns, middle, ticks, clock.addend);
  p->period_q32_ns = (uint64_t)frame_ticks * 20U * clock.addend;
  p->decimation = (uint16_t)(scan_ranks * (active.decimation + DAQ_GUARD_CONVERSIONS));
  p->frames = active.frames_per_packet - first;
  p->channels = output_channels; p->ranks = scan_ranks; p->neutral_mode = active.neutral_mode;
  p->rank_period_ticks = rank_ticks; p->frame_period_ticks = frame_ticks;
  p->accumulation = active.decimation; p->reserved = 0;
  memset(p->reserved_tail, 0, sizeof(p->reserved_tail));
  for (unsigned i = 0; i < DAQ_CHANNELS; ++i) {
    p->value_ids[i] = i < output_channels ? i : 255U;
    unsigned rank = i < 3 ? 0U : i < 6 ? 1U : 2U;
    p->offset_ns[i] = i < output_channels ? (uint32_t)daq_ticks_to_ns(rank * rank_ticks, clock.addend) : 0U;
  }
  p->ptp_epoch = clock.epoch; p->config_epoch = config_epoch; p->nominal_raw_hz = DAQ_RAW_HZ;
  p->uncertainty_ns = active.aperture_uncertainty_ns + start_uncertainty_ns +
    (uint32_t)(((uint64_t)(b - a) * 20U * clock.addend) >> 33) + 20U;
  /* Include the previous neutral burst when it contributes to interpolation.
   * All supported blocks/history span under 200 ms, well below one second. */
  uint32_t earliest = daq_scan_first_tick(first_index, active.decimation, scan_ranks, 0, active.aperture_ticks);
  if (subtract_neutral)
    earliest = daq_scan_first_tick(first_index - 1U, active.decimation, scan_ranks, 2, active.aperture_ticks);
  time_ok = time_ok && (clock.change_age_ms > 1000U ||
    (int32_t)(timer_origin + earliest - clock.changed_timer_tick) >= 0);
  p->flags = (time_ok ? DAQ_FLAG_TIME_VALID : 0U) |
    (ptp_servo_is_locked() ? DAQ_FLAG_PTP_LOCKED : 0U) |
    (active.aperture_calibrated ? DAQ_FLAG_APERTURE_CALIBRATED : 0U) |
    (output_channels == 8 ? DAQ_FLAG_NEUTRAL : 0U) |
    (subtract_neutral ? DAQ_FLAG_PHASE_NEUTRAL | DAQ_FLAG_NEUTRAL_INTERPOLATED : 0U);
  /* Flags 8/16 and bits 16..31 (ptpTimescale, currentUtcOffsetValid, UTC offset) need Announce
   * parsing, which this PTP stack doesn't do yet: left 0. */
  if (!time_ok) ++g_daq_stats.timestamp_invalid;
  /* The DMA stride is ranks; MQTT's packed row stride is logical channels.
   * Ignore ADC2's neutral-slot dummy. FPU affine operations have no per-row division. */
  for (unsigned j = first; j < active.frames_per_packet; ++j) {
    unsigned raw = j * scan_ranks;
    float *v = &p->values[(j - first) * output_channels];
    const uint32_t *r[3] = {&sums[0][slot][raw], &sums[1][slot][raw], &sums[2][slot][raw]};
    daq_convert_frame(r, zero_sum, gain_sum, active.neutral_mode, &previous_neutral, v);
  }
  if (subtract_neutral) {
    previous_neutral_index = index + active.frames_per_packet - 1U;
    previous_neutral_valid = true;
  }
  __DMB();
  if (!block_owned(seq)) {
    ++g_daq_stats.overruns; previous_neutral_valid = false; daq_packet_release(p); return;
  }
  if (xQueueSend(g_daq_ready_queue, &p, 0) != pdPASS) {
    ++g_daq_stats.queue_drops; daq_packet_release(p);
  } else {
    uint32_t depth = uxQueueMessagesWaiting(g_daq_ready_queue);
    if (depth > g_daq_stats.ready_high_water) g_daq_stats.ready_high_water = depth;
  }
  ++g_daq_stats.blocks; uint32_t elapsed = DWT->CYCCNT - start;
  if (elapsed > g_daq_stats.max_processing_cycles) g_daq_stats.max_processing_cycles = elapsed;
}
/** @brief Drive acquisition startup, mailbox changes, block processing and fault recovery.
 * @param arg Unused.
 * @details Configuration takes priority over fault recovery on each wake. DMA
 * faults retry after confirmed stop and 10 ms backoff; failed stop/startup leaves
 * capture stopped until another configuration request. Stop discards queued raw
 * work; independently owned ready packets keep their original epoch and layout.
 */
void daq_task_run(void *arg)
{
  (void)arg; processor = xTaskGetCurrentTaskHandle();
  DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;   /* enable DWT cycle counter for timing/timeouts */
  DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  (void)apply_capture(&g_daq_config);
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)); daq_config_t next;
    if (xQueueReceive(config_queue, &next, 0) == pdPASS) {
      g_daq_config = next;
      (void)apply_capture(&next);
      continue;
    }
    if (fault_pending) {
      ++g_daq_stats.restarts;
      if (!stop_capture()) {
        fault_pending = 0; ++g_daq_stats.stop_timeouts; g_daq_stats.fault = 7; continue;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      (void)apply_capture(&g_daq_config);
      continue;
    }
    uint32_t seq;
    while (xQueueReceive(raw_queue, &seq, 0) == pdPASS) { process_block(seq); consumed = seq + 1U; }
  }
}
/* Once a second: capture state and counters. PTP offsets already print per Sync. */
void daq_debug_task_run(void *arg)
{
  (void)arg;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    if (processor) g_daq_stats.task_stack_free_words = uxTaskGetStackHighWaterMark(processor);
    printf("DAQ run=%lu mode=%u cols=%u accum=%u blocks=%lu ov=%lu dma=%lu drop=%lu tsbad=%lu cycles=%lu fault=%lu restarts=%lu lock=%u\r\n",
      (unsigned long)g_daq_stats.running, (unsigned)active.neutral_mode, output_channels,
      (unsigned)active.decimation, (unsigned long)g_daq_stats.blocks,
      (unsigned long)g_daq_stats.overruns, (unsigned long)g_daq_stats.dma_errors,
      (unsigned long)g_daq_stats.queue_drops, (unsigned long)g_daq_stats.timestamp_invalid,
      (unsigned long)g_daq_stats.max_processing_cycles, (unsigned long)g_daq_stats.fault,
      (unsigned long)g_daq_stats.restarts, (unsigned)ptp_servo_is_locked());
    printf("MQTT conn=%lu connfail=%lu json=%lu json_drop=%lu daq2=%lu daq2_drop=%lu cbfail=%lu\r\n",
      (unsigned long)g_mqtt_stats.connections, (unsigned long)g_mqtt_stats.connect_failures,
      (unsigned long)g_mqtt_stats.json_published, (unsigned long)g_mqtt_stats.json_dropped,
      (unsigned long)g_mqtt_stats.daq2_published, (unsigned long)g_mqtt_stats.daq2_dropped,
      (unsigned long)g_mqtt_stats.failures);
    printf("SYS ETH full=%lu txerr=%lu rxdrop=%lu lin=%lu readymax=%lu heapmin=%lu daqstack=%lu ptp_timeouts=%lu\r\n",
      (unsigned long)g_eth_pipeline_stats.queue_full, (unsigned long)g_eth_pipeline_stats.tx_errors,
      (unsigned long)g_eth_pipeline_stats.rx_drops, (unsigned long)g_eth_pipeline_stats.tx_linearized,
      (unsigned long)g_daq_stats.ready_high_water, (unsigned long)xPortGetMinimumEverFreeHeapSize(),
      (unsigned long)g_daq_stats.task_stack_free_words, (unsigned long)g_ptp_update_timeouts);
  }
}
