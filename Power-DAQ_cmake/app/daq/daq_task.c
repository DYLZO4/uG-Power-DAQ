/**
 * @file daq_task.c
 * @brief Three-ADC capture, DMA ring handling, decimation into DAQ2 packets, and fault recovery.
 *
 * TIM1 triggers ADC1..3 once; they then scan continuously, each into a 4-block linked-list LPDMA
 * ring. A block is only processed once all three ADC rings have completed it, and its ring slot is
 * checked before and after processing so data DMA has already overwritten is never published.
 * The DAQ task never waits on MQTT: with no free packet slot the block is dropped and shows up
 * as a gap in first_output_index.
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
#include "node_config.h"
#include "ptp_slave.h"
#include "ptp_servo.h"
#include "eth_stats.h"
#include "mqtt_task.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#define RING_BLOCKS 4U   /**< DMA ring slots per ADC; a power of two */
/**
 * @brief Restart capture after this long without a block.
 *
 * A raw block completes every ~0.33/0.49 ms. The DMA interrupt checks for every fault it can see,
 * but if the interrupts stop altogether (lost IRQ, hung DMA, stopped ADC), nothing would.
 */
#define DAQ_STALL_MS 100U
#define DMA_ERRORS (DMA_CSR_DTEF | DMA_CSR_ULEF | DMA_CSR_USEF)   /**< DMA status flags treated as faults */
/**
 * @brief LPDMA linked-list node, fields in hardware fetch order, padded to 32 bytes.
 *
 * LPDMA forms each next-node address from the upper 16 bits in CLBAR and the lower
 * 16 bits in the node's link field, so all linked nodes must share one 64 KiB region.
 * The #nodes array occupies 384 bytes (3 ADCs x 4 nodes x 32 bytes). Aligning its
 * start to 512 bytes prevents it from crossing a 64 KiB boundary, since 512 divides into
 * 65536 exactly, and the array fits within one 512-byte slot. NOTE: This logic would no longer 
 * apply if the node size or count changes. This hardware restriction to not cross a 64 KiB boundary
 * applies only to nodes, not sample buffers.
 */
typedef struct {
  uint32_t ctr1;    /**< Transfer register 1: data widths, increment */
  uint32_t ctr2;    /**< Transfer register 2: request line, transfer event mode */
  uint32_t cbr1;    /**< Block register 1: block size in bytes */
  uint32_t csar;    /**< Source address: the ADC data register */
  uint32_t cdar;    /**< Destination address: this node's #samples block */
  uint32_t cllr;    /**< Link register: next node's address (low 16 bits) and update flags */
  uint32_t pad[2];  /**< Pads the node to 32 bytes */
} dma_node_t;
/** @brief Linked-list nodes, one ring per ADC; each node fills one #samples block. */
static dma_node_t nodes[3][RING_BLOCKS] __attribute__((aligned(512)));
/** @brief Raw ADC results: per ADC, RING_BLOCKS blocks of DAQ_DMA_SCANS scans. */
static uint32_t samples[3][RING_BLOCKS][DAQ_DMA_SCANS * DAQ_MAX_RANKS] __attribute__((aligned(32)));
static ADC_TypeDef *const adc[3] = {ADC1, ADC2, ADC3};   /**< ADC instances */
static DMA_Channel_TypeDef *const dma[3] = {LPDMA1_CH0, LPDMA1_CH1, LPDMA1_CH2};   /**< DMA channel per ADC */
static const IRQn_Type dma_irq[3] = {LPDMA1_CH0_IRQn, LPDMA1_CH1_IRQn, LPDMA1_CH2_IRQn};   /**< DMA IRQ per ADC */
static const uint32_t requests[3] = {0, 1, 79};   /**< LPDMA request lines for ADC1/2/3 */
static daq_packet_t packets[DAQ_POOL_SIZE];       /**< Packet pool storage */
static QueueHandle_t free_queue;     /**< Free packets (daq_packet_t *) */
static QueueHandle_t raw_queue;      /**< Sequence numbers of blocks all three ADCs have completed */
static QueueHandle_t config_queue;   /**< Pending config request (length 1, overwritten) */
QueueHandle_t g_daq_ready_queue;
static TaskHandle_t processor;       /**< The DAQ task, notified from the DMA ISRs */
static volatile uint32_t completed[3];   /**< Blocks completed per ADC ring */
static volatile uint32_t consumed;       /**< Blocks the task has processed */
static volatile uint32_t fault_pending;  /**< A fault halted conversions; the task recovers */
static daq_config_t active;          /**< Configuration of the running capture */
static uint32_t config_epoch;        /**< +1 per capture start; daq_packet_t::config_epoch */
static uint32_t timer_origin;        /**< TIM2 count at which TIM1 started (tick 0 of the capture) */
static uint32_t start_uncertainty_ns;   /**< Uncertainty of timer_origin */
static float zero_sum[DAQ_CHANNELS];    /**< Per channel, for daq_scaled_sum() */
static float gain_sum[DAQ_CHANNELS];    /**< Per channel, for daq_scaled_sum() */
static unsigned scan_ranks;          /**< Conversions per ADC scan */
static unsigned output_channels;     /**< 6 or 8 */
static uint32_t rank_ticks;          /**< Ticks between conversions */
static uint32_t frame_ticks;         /**< Ticks per output frame */
static daq_decimator_t decimator;    /**< Accumulator, carried across blocks */
static daq_packet_t *building;       /**< Packet being filled, carried across blocks */
static uint64_t next_output_index;   /**< Index of the next output frame */
static uint16_t skipped_frames;      /**< Frames still to drop after a missing packet slot */
static uint64_t packet_sequence;     /**< Next daq_packet_t::sequence */
static TickType_t last_block_tick;   /**< When the task last processed a block, or capture started */
/** @name Shield inputs
 *  Shield rev 1 CN7 pins: {port, pin, ADC channel, zero code, units per volt} in daq_signal_t order.
 *  Gains come from node_config.h (per node, set by CMake).
 *  @{ */
#define SHIELD_V ((float)(NODE_VOLTAGE_SCALE))   /**< Voltage gain, V per V */
#define SHIELD_I ((float)(NODE_CURRENT_SCALE))   /**< Current gain, A per V */
/** @brief Initialiser for daq_config_t::input. */
#define SHIELD_INPUTS { \
  {GPIOC, 2, 10, 2048.0f, SHIELD_V}, {GPIOC, 3, 11, 2048.0f, SHIELD_V}, \
  {GPIOB, 0, 0, 2048.0f, SHIELD_V}, {GPIOC, 0, 8, 2048.0f, SHIELD_I}, \
  {GPIOH, 5, 13, 2048.0f, SHIELD_I}, {GPIOH, 4, 12, 2048.0f, SHIELD_I}, \
  {GPIOE, 13, 9, 2048.0f, SHIELD_V}, {GPIOA, 4, 4, 2048.0f, SHIELD_I} }
/** @} */
/**
 * @brief Uncalibrated estimate of the trigger-to-sampling delay (~150 ns); measure it on the board.
 *
 * Decimation is set by daq_pipeline_init() for ~30 kHz frames since it depends on DAQ_RAW_HZ.
 */
#define DAQ_DEFAULT_APERTURE_TICKS ((int32_t)(150ULL * DAQ_TIMER_HZ / 1000000000ULL))
/** @brief Template for daq_shield_config(). */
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
/**
 * @brief Whether an input's port/pin/channel combination exists on an ADC.
 *
 * Shield pins on each ADC (DS15137): ADC1 PC0/PC2/PC3/PA4, ADC2 PC0/PC2/PC3/PH4/PH5/PB0,
 * ADC3 PH4/PH5/PB0/PE13.
 *
 * @param p        Input to check.
 * @param instance ADC, 0..2.
 * @return True if valid.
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
/**
 * @brief Checks a configuration's ranges, pins and that no pin is used twice.
 * @param c Configuration; may be NULL.
 * @return True if it can be applied.
 */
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
/**
 * @brief Waits for @p mask to be set/clear; gives up after 10 ms (or 100000 polls if DWT isn't running).
 * @param reg  Register to poll.
 * @param mask Bits to watch.
 * @param set  True to wait for any of them set, false for all clear.
 * @return False on timeout.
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
/** @brief Stops TIM1 and the ADCs. Continuous ADCs must be stopped explicitly; stopping TIM1 only removes the initial trigger. */
static void halt_conversions(void)
{
  TIM1->CR1 &= ~TIM_CR1_CEN;
  for (unsigned i = 0; i < 3; ++i)
    if ((adc[i]->CR & (ADC_CR_ADSTART | ADC_CR_ADSTP)) == ADC_CR_ADSTART)
      LL_ADC_REG_StopConversion(adc[i]);
}
/**
 * @brief Stops ADCs, TIM2 and DMA, releases the packet being built and flushes the raw queue.
 * @return False if any ADC or DMA channel didn't confirm the stop.
 */
static bool stop_capture(void)
{
  halt_conversions(); TIM2->CR1 &= ~TIM_CR1_CEN;
  g_daq_stats.running = 0;
  bool stopped = true;
  for (unsigned i = 0; i < 3; ++i) NVIC_DisableIRQ(dma_irq[i]);
  for (unsigned i = 0; i < 3; ++i) {
    if (adc[i]->CR & ADC_CR_ADSTART) {
      stopped &= wait_bits(&adc[i]->CR, ADC_CR_ADSTART, false);
    }
    LL_DMA_DisableChannel(dma[i]);
    stopped &= wait_bits(&dma[i]->CCR, DMA_CCR_EN, false);
    dma[i]->CFCR = 0x3F00U; NVIC_ClearPendingIRQ(dma_irq[i]);
  }
  if (building) { daq_packet_release(building); building = NULL; }
  xQueueReset(raw_queue);
  return stopped;
}
/**
 * @brief From the DMA ISR: stops conversions now and lets the DAQ task do the recovery.
 * @param code Value for daq_stats_t::fault.
 */
static void fault_isr(uint32_t code)
{
  halt_conversions(); g_daq_stats.fault = code; fault_pending = 1;
  BaseType_t wake = pdFALSE; vTaskNotifyGiveFromISR(processor, &wake); portYIELD_FROM_ISR(wake);
}
/**
 * @brief DMA interrupt body: one ADC ring finished a block; once all three have, queue it for processing.
 *
 * Faults out on a DMA error, if the interrupt was so late a completion may have been missed, or if
 * DMA is about to overwrite a block the task hasn't consumed.
 *
 * @param ch ADC/DMA channel, 0..2.
 */
static void dma_handler(unsigned ch)
{
  uint32_t status = dma[ch]->CSR; dma[ch]->CFCR = status & 0x3F00U;
  if (status & DMA_ERRORS) { ++g_daq_stats.dma_errors; fault_isr(1); return; }
  if (!(status & DMA_CSR_TCF) || fault_pending) return;
  uint32_t seq = completed[ch]++;
  uint32_t block_ticks = DAQ_DMA_SCANS * daq_raw_scan_ticks(scan_ranks);
  /* TCF is sticky, so two completions look like one: detect that from TIM2 instead */
  if ((int32_t)(TIM2->CNT - timer_origin - DAQ_START_TICKS - (seq + 1U) * block_ticks) >= (int32_t)block_ticks ||
      seq - consumed >= RING_BLOCKS - 1U || (adc[ch]->ISR & ADC_ISR_OVR)) {
    ++g_daq_stats.overruns; fault_isr(2); return;
  }
  /* Signed differences: correct across 32-bit counter wrap */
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
/** @brief LPDMA1 channel 0 (ADC1) interrupt. */
void LPDMA1_CH0_IRQHandler(void) { dma_handler(0); }
/** @brief LPDMA1 channel 1 (ADC2) interrupt. */
void LPDMA1_CH1_IRQHandler(void) { dma_handler(1); }
/** @brief LPDMA1 channel 2 (ADC3) interrupt. */
void LPDMA1_CH2_IRQHandler(void) { dma_handler(2); }
/**
 * @brief Configures ADCs, DMA rings and timers, starts them, and records TIM1's start phase on TIM2.
 *
 * On failure the caller must stop_capture() to undo a partial setup.
 *
 * @param c Configuration to start with.
 * @return False if the config is invalid, HCLK isn't DAQ_TIMER_HZ, or the hardware didn't respond.
 */
static bool start_capture(const daq_config_t *c)
{
  /* All tick arithmetic (and TIM2->PTP mapping) assumes HCLK == DAQ_TIMER_HZ */
  if (!valid_config(c) || SystemCoreClock != DAQ_TIMER_HZ) return false;
  active = *c; consumed = fault_pending = 0;
  scan_ranks = daq_scan_ranks(c->neutral_mode);
  output_channels = c->neutral_mode == DAQ_NEUTRAL_DISABLED ? 6U : 8U;
  rank_ticks = DAQ_CONVERSION_TICKS;
  frame_ticks = c->decimation * daq_raw_scan_ticks(scan_ranks);
  memset(&decimator, 0, sizeof(decimator)); next_output_index = 0; skipped_frames = 0;
  for (unsigned i = 0; i < output_channels; ++i) {
    zero_sum[i] = c->input[i].zero_code * c->decimation;
    gain_sum[i] = -c->input[i].units_per_volt * c->reference_volts / (4096.0f * c->decimation);
  }
  memset((void *)completed, 0, sizeof(completed)); xQueueReset(raw_queue);
  HAL_RCC_GPIOA_EnableClock(); HAL_RCC_GPIOB_EnableClock(); HAL_RCC_GPIOC_EnableClock();
  HAL_RCC_GPIOD_EnableClock(); HAL_RCC_GPIOE_EnableClock(); HAL_RCC_GPIOF_EnableClock();
  HAL_RCC_GPIOG_EnableClock(); HAL_RCC_GPIOH_EnableClock(); HAL_RCC_LPDMA1_EnableClock();
  LL_RCC_SetADCDACClockSource(LL_RCC_ADCDAC_CLKSOURCE_HCLK);
  LL_RCC_SetADCDACPrescaler(LL_RCC_ADCDAC_PRESCALER_4);
  HAL_RCC_ADC12_EnableClock(); HAL_RCC_ADC3_EnableClock();
  HAL_RCC_TIM1_EnableClock(); HAL_RCC_TIM2_EnableClock();
  /* ADSYNC order required by ST: ADC clocks, timer + ADSYNC, arm ADCs, then CEN */
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_OPM;
  TIM1->CR2 = TIM_CR2_MMS_0 | TIM_CR2_MMS2_1; /* TRGO = enable, TRGO2 = update (triggers the ADCs) */
  TIM1->PSC = 0; TIM1->ARR = DAQ_START_TICKS - 1U; TIM1->RCR = 0;
  TIM1->EGR = TIM_EGR_UG; TIM1->CNT = 0; TIM1->SR = 0;
  TIM1->CR2 |= TIM_CR2_ADSYNC;
  TIM2->CR1 = 0; TIM2->PSC = 0; TIM2->ARR = UINT32_MAX;
  TIM2->EGR = TIM_EGR_UG; TIM2->CNT = 0; TIM2->SR = 0;
  TIM2->SMCR = 0; /* free-running on HCLK, like the PTP counter: TIM2 ticks map onto PTP time */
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
    LL_ADC_REG_SetSequencerDiscont(adc[i], LL_ADC_REG_SEQ_DISCONT_DISABLE);
    LL_ADC_REG_SetContinuousMode(adc[i], LL_ADC_REG_CONV_CONTINUOUS);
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
    /* Oversampling stays disabled: V/I[/neutral] alternate on every raw scan. The task sums
     * successive scans while linked-list DMA keeps acquiring into the other ring slots. */
    for (unsigned j = 0; j < RING_BLOCKS; ++j) {
      dma_node_t *n = &nodes[i][j];
      n->ctr1 = LL_DMA_SRC_DATA_WIDTH_WORD | LL_DMA_DEST_DATA_WIDTH_WORD | DMA_CTR1_DINC;
      n->ctr2 = requests[i] | LL_DMA_LINKEDLIST_XFER_EVENT_BLOCK;
      n->cbr1 = DAQ_DMA_SCANS * scan_ranks * sizeof(uint32_t); n->csar = (uint32_t)&adc[i]->DR;
      n->cdar = (uint32_t)samples[i][j];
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
  /* Measure where TIM1 actually started relative to TIM2 rather than assume the ADSYNC delay;
   * every sample time is derived from this origin */
  uint32_t irq_mask = __get_PRIMASK(); __disable_irq();
  TIM2->CR1 |= TIM_CR1_CEN;
  TIM1->CR1 |= TIM_CR1_CEN;
  for (unsigned attempt = 0; attempt < 64 && TIM1->CNT == 0 && TIM2->CNT < DAQ_START_TICKS; ++attempt) {}
  uint32_t before = TIM2->CNT, phase = TIM1->CNT, after = TIM2->CNT;
  if (!phase || after >= DAQ_START_TICKS) {
    TIM1->CR1 &= ~TIM_CR1_CEN; __set_PRIMASK(irq_mask); return false;
  }
  timer_origin = before + (after - before) / 2U - phase;
  __set_PRIMASK(irq_mask);
  start_uncertainty_ns = (uint32_t)(((uint64_t)(after - before + 4U) * 1000000000U) / DAQ_TIMER_HZ);
  ptp_capture_restarted();
  last_block_tick = xTaskGetTickCount();
  g_daq_stats.running = 1; return true;
}
/**
 * @brief Stops, then starts with @p config.
 *
 * On failure capture stays stopped with fault 4 (start failed) or 7 (stop unconfirmed: the DMA
 * nodes aren't rewritten while hardware might still use them).
 *
 * @param config Configuration to start with.
 * @return True if capture is running.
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
/**
 * @brief Whether block @p seq's ring slot is still safe to read.
 * @param seq Block sequence number.
 * @return False if DMA may already have started overwriting it, or capture faulted.
 */
static bool block_owned(uint32_t seq)
{
  for (unsigned i = 0; i < 3; ++i)
    if (completed[i] - seq >= RING_BLOCKS || (adc[i]->ISR & ADC_ISR_OVR)) return false;
  return g_daq_stats.running && !fault_pending;
}
/** @brief Halts capture with an overrun fault (2) after the task fell behind the DMA ring. */
static void processing_overrun(void)
{
  ++g_daq_stats.overruns; halt_conversions();
  g_daq_stats.fault = 2; fault_pending = 1;
}
/**
 * @brief Fills in a full packet's header: timestamps, layout and flags.
 *
 * Timestamped at publication so TIME_VALID covers every raw sample contributing to the packet.
 *
 * @param p Packet with all frames written.
 */
static void finish_packet(daq_packet_t *p)
{
  bool subtract_neutral = active.neutral_mode == DAQ_NEUTRAL_MCU;
  uint64_t first_index = p->first_output_index;
  uint32_t origin = timer_origin + (subtract_neutral ? daq_raw_scan_ticks(scan_ranks) : 0U);
  ptp_clock_snapshot_t clock; uint32_t a, b;
  taskENTER_CRITICAL(); a = TIM2->CNT;
  bool time_ok = ptp_clock_snapshot(&clock); b = TIM2->CNT; taskEXIT_CRITICAL();
  uint32_t ticks = origin + daq_scan_center_tick(first_index, active.decimation, scan_ranks, 0, active.aperture_ticks);
  uint32_t middle = a + (uint32_t)(b - a) / 2U;
  p->magic = 0x32514144U; p->version = 2; p->header_bytes = 128;
  p->sequence = packet_sequence++;
  p->first_time_ns = daq_time_at_tick(clock.time_ns, middle, ticks, clock.addend);
  p->period_q32_ns = (uint64_t)frame_ticks * 20U * clock.addend;
  p->decimation = (uint16_t)(scan_ranks * active.decimation);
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
  /* TIME_VALID: no PTP rate/phase change since the earliest sample this packet depends on
   * (including the previous VN when interpolating). A change over 1 s ago is always before it. */
  uint32_t earliest = daq_scan_first_tick(first_index, active.decimation, scan_ranks, 0, active.aperture_ticks);
  if (subtract_neutral) earliest -= DAQ_CONVERSION_TICKS;
  time_ok = time_ok && (clock.change_age_ms > 1000U ||
    (int32_t)(origin + earliest - clock.changed_timer_tick) >= 0);
  p->flags = (time_ok ? DAQ_FLAG_TIME_VALID : 0U) |
    (ptp_servo_is_locked() ? DAQ_FLAG_PTP_LOCKED : 0U) |
    (active.aperture_calibrated ? DAQ_FLAG_APERTURE_CALIBRATED : 0U) |
    (output_channels == 8 ? DAQ_FLAG_NEUTRAL : 0U) |
    (subtract_neutral ? DAQ_FLAG_PHASE_NEUTRAL | DAQ_FLAG_NEUTRAL_INTERPOLATED : 0U);
  int16_t utc_offset_s;
  if (ptp_slave_utc_offset(&utc_offset_s)) {
    p->flags |= DAQ_FLAG_UTC_OFFSET | ((uint32_t)(uint16_t)utc_offset_s << DAQ_FLAG_UTC_OFFSET_SHIFT);
  }
  if (ptp_slave_announce_info().ptp_timescale) p->flags |= DAQ_FLAG_PTP_TIMESCALE;
  if (!time_ok) ++g_daq_stats.timestamp_invalid;
}
/**
 * @brief Reduces one DMA block of raw scans into output frames and publishes completed packets.
 *
 * Carries both the accumulator and a partial output packet across DMA blocks. Completed packets
 * are staged until ownership of the entire source block is confirmed.
 *
 * @param seq Block sequence number from the raw queue.
 */
static void process_block(uint32_t seq)
{
  uint32_t start = DWT->CYCCNT;
  daq_packet_t *pending[DAQ_POOL_SIZE]; unsigned pending_count = 0;
  if (!block_owned(seq)) { processing_overrun(); return; }
  unsigned slot = seq & (RING_BLOCKS - 1U);
  for (unsigned scan = 0; scan < DAQ_DMA_SCANS;) {
    unsigned raw = scan * scan_ranks;
    const uint32_t *r[3] = {&samples[0][slot][raw], &samples[1][slot][raw], &samples[2][slot][raw]};
    if (active.neutral_mode == DAQ_NEUTRAL_MCU && !decimator.have_neutral)
      ++g_daq_stats.alignment_warmup_scans;
    bool ready;
    scan += daq_accumulate_scans(&decimator, r, active.neutral_mode, active.decimation,
                                 DAQ_DMA_SCANS - scan, &ready);
    if (!ready) continue;
    uint64_t index = next_output_index++;
    if (skipped_frames) { --skipped_frames; continue; }
    if (!building) {
      if (xQueueReceive(free_queue, &building, 0) != pdPASS) {
        ++g_daq_stats.queue_drops; skipped_frames = active.frames_per_packet - 1U; continue;
      }
      building->first_output_index = index; building->frames = 0;
    }
    daq_convert_frame(&decimator, zero_sum, gain_sum, active.neutral_mode,
                      &building->values[building->frames * output_channels]);
    if (++building->frames == active.frames_per_packet) {
      configASSERT(pending_count < DAQ_POOL_SIZE);
      pending[pending_count++] = building; building = NULL;
    }
  }
  __DMB();
  if (!block_owned(seq)) {
    for (unsigned i = 0; i < pending_count; ++i) daq_packet_release(pending[i]);
    processing_overrun(); return;
  }
  for (unsigned i = 0; i < pending_count; ++i) {
    daq_packet_t *p = pending[i]; finish_packet(p);
    if (xQueueSend(g_daq_ready_queue, &p, 0) != pdPASS) {
      ++g_daq_stats.queue_drops; daq_packet_release(p);
    } else {
      uint32_t depth = uxQueueMessagesWaiting(g_daq_ready_queue);
      if (depth > g_daq_stats.ready_high_water) g_daq_stats.ready_high_water = depth;
    }
  }
  ++g_daq_stats.blocks; uint32_t elapsed = DWT->CYCCNT - start;
  if (elapsed > g_daq_stats.max_processing_cycles) g_daq_stats.max_processing_cycles = elapsed;
}
/*
 * A new config request wins over fault recovery. After a DMA/overrun fault, capture restarts
 * after 10 ms; if stop or start fails it stays off until the next config request.
 */
void daq_task_run(void *arg)
{
  (void)arg; processor = xTaskGetCurrentTaskHandle();
  DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;   /* DWT cycle counter: wait_bits() timeouts and stats */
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
    while (xQueueReceive(raw_queue, &seq, 0) == pdPASS) {
      process_block(seq); consumed = seq + 1U; last_block_tick = xTaskGetTickCount();
    }
    if (g_daq_stats.running && !fault_pending &&
        (xTaskGetTickCount() - last_block_tick) > pdMS_TO_TICKS(DAQ_STALL_MS)) {
      halt_conversions(); ++g_daq_stats.stalls; g_daq_stats.fault = 5; fault_pending = 1;
    }
  }
}
/* Once a second: capture state and counters. PTP offsets already print per Sync. */
void daq_debug_task_run(void *arg)
{
  (void)arg;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    if (processor) g_daq_stats.task_stack_free_words = uxTaskGetStackHighWaterMark(processor);
    printf("DAQ run=%lu mode=%u cols=%u accum=%u blocks=%lu ov=%lu dma=%lu drop=%lu tsbad=%lu cycles=%lu fault=%lu restarts=%lu stalls=%lu lock=%u\r\n",
      (unsigned long)g_daq_stats.running, (unsigned)active.neutral_mode, output_channels,
      (unsigned)active.decimation, (unsigned long)g_daq_stats.blocks,
      (unsigned long)g_daq_stats.overruns, (unsigned long)g_daq_stats.dma_errors,
      (unsigned long)g_daq_stats.queue_drops, (unsigned long)g_daq_stats.timestamp_invalid,
      (unsigned long)g_daq_stats.max_processing_cycles, (unsigned long)g_daq_stats.fault,
      (unsigned long)g_daq_stats.restarts, (unsigned long)g_daq_stats.stalls,
      (unsigned)ptp_servo_is_locked());
    printf("MQTT conn=%lu connfail=%lu json=%lu json_drop=%lu ptp=%lu daq2=%lu daq2_drop=%lu cbfail=%lu\r\n",
      (unsigned long)g_mqtt_stats.connections, (unsigned long)g_mqtt_stats.connect_failures,
      (unsigned long)g_mqtt_stats.json_published, (unsigned long)g_mqtt_stats.json_dropped,
      (unsigned long)g_mqtt_stats.ptp_published,
      (unsigned long)g_mqtt_stats.daq2_published, (unsigned long)g_mqtt_stats.daq2_dropped,
      (unsigned long)g_mqtt_stats.failures);
    printf("SYS ETH full=%lu txerr=%lu rxdrop=%lu lin=%lu readymax=%lu heapmin=%lu daqstack=%lu ptp_timeouts=%lu\r\n",
      (unsigned long)g_eth_pipeline_stats.queue_full, (unsigned long)g_eth_pipeline_stats.tx_errors,
      (unsigned long)g_eth_pipeline_stats.rx_drops, (unsigned long)g_eth_pipeline_stats.tx_linearized,
      (unsigned long)g_daq_stats.ready_high_water, (unsigned long)xPortGetMinimumEverFreeHeapSize(),
      (unsigned long)g_daq_stats.task_stack_free_words, (unsigned long)g_ptp_update_timeouts);
  }
}
