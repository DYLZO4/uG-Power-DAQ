/**
 * @file daq_task.h
 * @brief Three-ADC capture pipeline: configuration, DAQ2 packet format, packet pool and tasks.
 */
#ifndef DAQ_TASK_H
#define DAQ_TASK_H
#include <stdint.h>
#include <stdbool.h>
#include "stm32c5xx.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "daq_layout.h"
#ifndef DAQ_BOOT_NEUTRAL_MODE
#define DAQ_BOOT_NEUTRAL_MODE 0 /**< daq_neutral_mode_t at boot; set by CMake DAQ_SHIELD_PROFILE */
#endif
#define DAQ_MAX_FRAMES 128U             /**< Per packet; sizes the pool, so check RAM if raised */
#define DAQ_POOL_SIZE 12U               /**< Packets in the pool */
/** @name daq_packet_t::flags
 *  @{ */
#define DAQ_FLAG_PTP_LOCKED 1U          /**< ptp_servo_is_locked() when the packet was built */
#define DAQ_FLAG_TIME_VALID 2U          /**< No PTP rate/phase change during any contributing sample */
#define DAQ_FLAG_APERTURE_CALIBRATED 4U /**< aperture_ticks comes from an external phase calibration */
#define DAQ_FLAG_PTP_TIMESCALE 8U       /**< The master announces TAI (ptpTimescale), not ARB */
#define DAQ_FLAG_UTC_OFFSET 16U         /**< Bits 16..31 hold the master's TAI - UTC (int16 s; 0 on ARB) */
#define DAQ_FLAG_UTC_OFFSET_SHIFT 16U   /**< Position of the TAI - UTC offset in flags */
#define DAQ_FLAG_NEUTRAL 32U           /**< VN/IN columns present */
#define DAQ_FLAG_PHASE_NEUTRAL 64U     /**< VA/VB/VC are phase-to-neutral */
#define DAQ_FLAG_NEUTRAL_INTERPOLATED 128U /**< The subtracted VN was interpolated to the phase sample times */
/** @} */

/** @brief One analog input on the shield. */
typedef struct {
  GPIO_TypeDef *port;   /**< GPIO port */
  uint8_t pin;          /**< Pin number 0..15, not a HAL bitmask */
  uint8_t channel;      /**< ADC input number; valid_pin() checks the port/pin/ADC combination */
  float zero_code;      /**< 12-bit code at zero signal */
  float units_per_volt; /**< V or A per volt at the pin; the shield's inversion is applied separately */
} daq_input_t;

/** @brief Capture configuration. Applied by stopping and re-arming all three ADCs. */
typedef struct {
  daq_input_t input[DAQ_CHANNELS]; /**< daq_signal_t order */
  daq_neutral_mode_t neutral_mode; /**< Neutral handling */
  uint16_t decimation;            /**< Successive complete raw scans averaged per frame, 1..1020 */
  uint16_t frames_per_packet;     /**< 16..128 */
  float reference_volts;          /**< Measured VREF+ */
  int32_t aperture_ticks;         /**< Trigger-to-sampling delay, DAQ_TIMER_HZ ticks */
  uint32_t aperture_uncertainty_ns; /**< Uncertainty of aperture_ticks, added to uncertainty_ns */
  bool aperture_calibrated;       /**< Set only after an external phase calibration */
} daq_config_t;

/**
 * @brief DAQ2 packet: 128-byte header then frames x channels float32, rows packed at `channels` stride.
 *
 * The payload is 128 + frames * channels * 4 bytes. Column c of frame i was sampled at
 * @code first_time_ns + ((i * period_q32_ns) >> 32) + offset_ns[c] @endcode
 * (centres of the averaged same-channel samples, PTP/TAI time). Trust the time only with
 * TIME_VALID and PTP_LOCKED; absolute phase also needs aperture calibration. Without UTC_OFFSET,
 * the master hasn't announced a usable TAI - UTC offset yet and consumers apply their own.
 */
typedef struct {
  uint32_t magic;                /**< "DAQ2" */
  uint16_t version;              /**< 2 */
  uint16_t header_bytes;         /**< 128 */
  uint64_t sequence;             /**< Per packet built; drops for lack of a slot don't consume one */
  uint64_t first_output_index;   /**< Frame index since capture start; gaps show dropped data */
  uint64_t first_time_ns;        /**< PTP time of column 0 of the first frame */
  uint64_t period_q32_ns;        /**< Frame period in ns * 2^32 */
  uint16_t decimation;           /**< ranks * accumulation: raw conversions per ADC per output frame */
  uint16_t frames;               /**< Frames in this packet */
  uint32_t flags;                /**< DAQ_FLAG_* */
  uint32_t ptp_epoch;            /**< Changes on every PTP step: don't interpolate across one */
  uint32_t uncertainty_ns;       /**< Mapping + aperture only; excludes PTP, analog and interpolation error */
  uint32_t config_epoch;         /**< Changes on every capture (re)start */
  uint32_t nominal_raw_hz;       /**< Per-ADC conversion rate, not per-signal */
  uint16_t channels;             /**< 6 or 8 */
  uint8_t ranks;                 /**< Conversions per ADC scan */
  uint8_t neutral_mode;          /**< daq_neutral_mode_t */
  uint32_t rank_period_ticks;    /**< Ticks between successive conversions on one ADC */
  uint16_t accumulation;         /**< Scans averaged per frame */
  uint16_t reserved;             /**< 0 */
  uint8_t value_ids[DAQ_CHANNELS]; /**< daq_signal_t per column, 255 = unused */
  uint32_t offset_ns[DAQ_CHANNELS]; /**< Sampling offset of each column from the phase voltages */
  uint32_t frame_period_ticks;   /**< Frame period in timer ticks */
  uint32_t reserved_tail[2];     /**< Pads the header to 128 bytes */
  float values[DAQ_MAX_FRAMES * DAQ_CHANNELS];  /**< frames x channels samples, V or A */
} daq_packet_t;

/** @brief Wrapping counters for the DAQStats line; not a coherent snapshot. */
typedef struct {
  volatile uint32_t blocks;             /**< DMA blocks processed */
  volatile uint32_t dma_errors;         /**< DMA transfer/link/user-setting errors */
  volatile uint32_t overruns;           /**< Late DMA completion, ADC overrun, or a ring slot reused before processing */
  volatile uint32_t queue_drops;        /**< No free packet slot / ready queue full */
  volatile uint32_t timestamp_invalid;  /**< Packets built without TIME_VALID */
  volatile uint32_t max_processing_cycles; /**< DWT cycles, including preemption */
  volatile uint32_t ready_high_water;   /**< Highest ready queue depth seen */
  volatile uint32_t restarts;           /**< Recoveries after acquisition faults */
  volatile uint32_t stalls;             /**< Capture running but no block for DAQ_STALL_MS: restarted */
  volatile uint32_t config_errors;      /**< Captures that failed to start */
  volatile uint32_t alignment_warmup_scans; /**< One raw scan at startup supplies neutral history */
  volatile uint32_t stop_timeouts;      /**< ADC/DMA didn't confirm stop: capture stays off until the next config request */
  volatile uint32_t running;            /**< 1 while capture is running */
  volatile uint32_t fault;              /**< Last fault: 1 DMA, 2 overrun, 3 raw queue full, 4 start failed, 5 stall, 7 stop unconfirmed */
  volatile uint32_t task_stack_free_words; /**< DAQ task stack high-water mark */
} daq_stats_t;
/** @brief The configuration last applied. Don't edit during capture; use daq_request_config(). */
extern daq_config_t g_daq_config;
/** @brief The pipeline's counters. */
extern daq_stats_t g_daq_stats;
/** @brief Filled packets (daq_packet_t *). The consumer owns a dequeued packet until it calls daq_packet_release(). */
extern QueueHandle_t g_daq_ready_queue;

/**
 * @brief Creates the queues and fills the free pool; call once before creating the DAQ/MQTT tasks.
 * @return False if a queue couldn't be created.
 */
bool daq_pipeline_init(void);
/**
 * @brief Validates and queues a new configuration (a newer request replaces a pending one).
 *
 * The restart is asynchronous: check g_daq_stats.fault and config_epoch to see whether it took.
 *
 * @param config Configuration to apply; copied.
 * @return False if @p config is invalid or the pipeline isn't initialised.
 */
bool daq_request_config(const daq_config_t *config);
/**
 * @brief Raw scans averaged for the frame rate nearest @p target_hz (30 kHz -> 26 six-channel, 17 eight).
 * @param target_hz Desired frame rate.
 * @param mode      Neutral mode, which sets the scan length.
 * @return Value for daq_config_t::decimation.
 */
uint16_t daq_decimation_for_rate(uint32_t target_hz, daq_neutral_mode_t mode);
/**
 * @brief Fills in the shield defaults (nominal schematic gains, ~30 kHz) for daq_request_config().
 * @param[out] config Configuration to fill; ignored if NULL.
 * @param mode        Neutral mode.
 */
void daq_shield_config(daq_config_t *config, daq_neutral_mode_t mode);
/**
 * @brief Returns a slot to the pool. Exactly once per dequeued packet, from task context.
 * @param packet Packet taken from g_daq_ready_queue.
 */
void daq_packet_release(daq_packet_t *packet);
/**
 * @brief Entry point of the DAQ task; never returns.
 *
 * Starts capture with g_daq_config, then processes completed DMA blocks into packets, applies
 * configuration requests, and recovers from faults and stalls.
 *
 * @param pvParameters Unused.
 */
void daq_task_run(void *pvParameters);
/**
 * @brief Entry point of the debug task: once a second, prints DAQ, MQTT and network counters on the UART.
 * @param pvParameters Unused.
 */
void daq_debug_task_run(void *pvParameters);
#endif /* DAQ_TASK_H */
