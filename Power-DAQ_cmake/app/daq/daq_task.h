/**
 * @file daq_task.h
 * @brief Six/eight-signal shield configuration, wire format and packet ownership.
 * @defgroup daq Acquisition pipeline
 * @brief TIM1-triggered hardware accumulation, DMA rings and bounded handoff.
 * @details Three ADCs share each slot; a frame contains two or three slots. See
 * @ref pipeline_overview for timing, overload policy and board validation.
 * @{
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
#define DAQ_BOOT_NEUTRAL_MODE 0 /**< CMake DAQ_SHIELD_PROFILE selects the startup mode. */
#endif
#define DAQ_MAX_FRAMES 128U             /**< Changing capacity requires MQTT/RAM review. */
#define DAQ_POOL_SIZE 12U               /**< Static slots shared by queues and MQTT. */
#define DAQ_FLAG_PTP_LOCKED 1U          /**< Ten accepted small offsets and fresh servo state. */
#define DAQ_FLAG_TIME_VALID 2U          /**< All contributing windows follow the latest clock update. */
#define DAQ_FLAG_APERTURE_CALIBRATED 4U /**< User has measured aperture correction. */
#define DAQ_FLAG_NEUTRAL 32U           /**< VN/IN columns present. */
#define DAQ_FLAG_PHASE_NEUTRAL 64U     /**< VA/VB/VC are phase-to-neutral measurements. */
#define DAQ_FLAG_NEUTRAL_INTERPOLATED 128U /**< Subtraction used a linear neutral estimate. */

/** @brief Pin and affine calibration for a logical signal; routing follows daq_slot_signal(). */
typedef struct {
  GPIO_TypeDef *port;    /**< Supported shield GPIO port, checked with pin/channel/ADC tuple. */
  uint8_t pin;          /**< GPIO pin number 0..15, not a HAL pin bitmask. */
  uint8_t channel;      /**< ADC input number; checked against supported shield-pin mappings. */
  float zero_code;      /**< Calibrated 12-bit code at zero signal; default 2048. */
  float units_per_volt; /**< Measured V or A per input volt; inversion is separate. */
} daq_input_t;

/** @brief Complete configuration applied by stopping/rearming all three ADCs. */
typedef struct {
  daq_input_t input[DAQ_CHANNELS]; /**< VA,VB,VC,IA,IB,IC,VN,IN calibration records. */
  daq_neutral_mode_t neutral_mode; /**< Disabled, backend subtraction, or MCU subtraction. */
  uint16_t decimation;            /**< Back-to-back samples per rank sum, 1..1020. */
  uint16_t frames_per_packet;     /**< Complete six/eight-column frames, 16..128 before warmup. */
  float reference_volts;          /**< Measured reference voltage, positive and finite. */
  int32_t aperture_ticks;         /**< Common analog aperture after trigger, in DAQ_TIMER_HZ ticks. */
  uint32_t aperture_uncertainty_ns; /**< User estimate; default is not a measured bound. */
  bool aperture_calibrated;       /**< Set only after external phase calibration. */
} daq_config_t;

/**
 * @brief DAQ2: 128-byte header and tightly packed six/eight-column float32 frames.
 * @details Publish 128 + frames * channels * sizeof(float) bytes. Column c in
 * frame i is at first_time_ns + ((i * period_q32_ns) >> 32) + offset_ns[c].
 * These are burst averaging centers, not DMA completion times. MCU-subtracted
 * voltages refer to the phase center and use interpolated neutral; VN remains raw.
 * See DAQ_PIPELINE.md for filter gaps, interpolation error and calibration.
 * @note Require TIME_VALID and PTP_LOCKED for synchronized use. Flags 3/4 and
 * bits 16..31 are reserved for Announce's ptpTimescale/currentUtcOffset; this PTP
 * stack doesn't parse Announce yet, so they are 0 and the time is TAI.
 * Absolute phase still requires aperture calibration.
 */
typedef struct {
  uint32_t magic;                /**< Wire bytes DAQ2. */
  uint16_t version;              /**< Format version, currently 2. */
  uint16_t header_bytes;         /**< Offset of values, currently 128. */
  uint64_t sequence;             /**< Assigned after obtaining a slot; not every drop creates a gap. */
  uint64_t first_output_index;   /**< Capture-relative index; pool drops leave gaps here. */
  uint64_t first_time_ns;        /**< First window center on the master's time scale. */
  uint64_t period_q32_ns;        /**< Output period in nanoseconds multiplied by 2^32. */
  uint16_t decimation;           /**< Total nominal frame divider: ranks * (accumulation + 4). */
  uint16_t frames;               /**< Valid rows in values. */
  uint32_t flags;                /**< Timing/calibration/time-properties bits. */
  uint32_t ptp_epoch;            /**< Incremented by coarse PTP steps. */
  uint32_t uncertainty_ns;       /**< Mapping/aperture estimate; excludes master/path/analog/interpolation errors. */
  uint32_t config_epoch;         /**< Capture startup generation, including recovery. */
  uint32_t nominal_raw_hz;       /**< ADC back-to-back conversion rate, not each signal's rate. */
  uint16_t channels;             /**< Six without neutral, eight with neutral. */
  uint8_t ranks;                 /**< Two/three equal slots per ADC scan. */
  uint8_t neutral_mode;          /**< daq_neutral_mode_t on the wire. */
  uint32_t rank_period_ticks;    /**< TIM1 period in nominal DAQ_TIMER_HZ ticks. */
  uint16_t accumulation;         /**< Hardware raw samples per rank sum. */
  uint16_t reserved;             /**< Zero; reserved for future format extensions. */
  uint8_t value_ids[DAQ_CHANNELS]; /**< daq_signal_t IDs; unused entries are 255. */
  uint32_t offset_ns[DAQ_CHANNELS]; /**< Per-column sampling-center offset from phase voltages. */
  uint32_t frame_period_ticks;   /**< ranks * rank_period_ticks. */
  uint32_t reserved_tail[2];     /**< Zero; header ends at byte 128. */
  float values[DAQ_MAX_FRAMES * DAQ_CHANNELS]; /**< Packed row stride is channels, not capacity. */
} daq_packet_t;

/** @brief Cumulative observations; uint32 counters wrap naturally.
 * @note Volatile permits observation, not an atomic multi-field snapshot.
 */
typedef struct {
  volatile uint32_t blocks;             /**< Blocks reaching the final ownership check. */
  volatile uint32_t dma_errors;         /**< DMA transfer/setting/linked-list errors. */
  volatile uint32_t overruns;           /**< Late completion, ADC overrun or ownership loss. */
  volatile uint32_t queue_drops;        /**< Blocks dropped when packet/ready capacity is full. */
  volatile uint32_t timestamp_invalid;  /**< Packets with invalid time mapping. */
  volatile uint32_t max_processing_cycles; /**< DWT maximum, including preemption. */
  volatile uint32_t ready_high_water;   /**< Observed ready-queue peak. */
  volatile uint32_t restarts;           /**< Recovery attempts after acquisition faults. */
  volatile uint32_t config_errors;      /**< Runtime configuration/startup failures. */
  volatile uint32_t alignment_warmup_frames; /**< First frame omitted after missing neutral history. */
  volatile uint32_t stop_timeouts;       /**< Stop unconfirmed; no rearm until a later request succeeds. */
  volatile uint32_t running;            /**< Capture has been armed and started. */
  volatile uint32_t fault;              /**< Last fault 1..7; see DAQ_PIPELINE.md. */
  volatile uint32_t task_stack_free_words; /**< Minimum DAQ stack headroom, in words. */
} daq_stats_t;
extern daq_config_t g_daq_config; /**< Defaults/latest request; do not edit during capture. */
extern daq_stats_t g_daq_stats;   /**< Acquisition diagnostics. */
/** @brief Consumer owns a dequeued packet pointer until daq_packet_release(). */
extern QueueHandle_t g_daq_ready_queue;

/** @brief Create queues and populate the static free pool.
 * @pre Call once before creating DAQ/MQTT tasks.
 * @return True if all queues were allocated; false prevents task startup.
 */
bool daq_pipeline_init(void);
/** @brief Copy a complete configuration into the one-entry overwrite mailbox.
 * @param[in] config Copied before return; caller retains its storage.
 * @return True on validation/submission, not confirmation of hardware startup.
 * @pre Task context; mapping validation supports the eight shield GPIO pins.
 * @note New pending requests replace older ones. Restart is asynchronous; inspect fault/epoch.
 */
bool daq_request_config(const daq_config_t *config);
/** @brief Choose the closest nominal output rate.
 * @param target_hz Complete frames/s; zero selects maximum accumulation.
 * @param mode Determines two/three slots per frame.
 * @return Accumulation ratio 1..1020; at 100 MHz 30000 -> 22 (six), 13 (eight).
 */
uint16_t daq_decimation_for_rate(uint32_t target_hz, daq_neutral_mode_t mode);
/** @brief Fill a complete shield preset with nominal schematic gains and near-30 kHz timing.
 * @param[out] config Caller storage, retained by caller.
 * @param mode Disabled, backend, or MCU subtraction.
 * @note Submit using daq_request_config(); calibrated gains/zero codes may be changed first.
 */
void daq_shield_config(daq_config_t *config, daq_neutral_mode_t mode);
/** @brief Return an owned slot to the free queue without waiting.
 * @param[in] packet Pool pointer owned after ready-queue dequeue.
 * @pre Task context; release exactly once after lwIP copies the payload or on drop.
 * @note Caller must supply a valid, singly owned pool pointer; configASSERT
 * detects free-queue overflow, not every invalid/double release.
 */
void daq_packet_release(daq_packet_t *packet);
/** @brief Priority-26 capture entry driven by DMA notifications.
 * @param pvParameters Unused.
 */
void daq_task_run(void *pvParameters);
/** @brief Priority-1, once-per-second UART/stack diagnostics.
 * @param pvParameters Unused.
 */
void daq_debug_task_run(void *pvParameters);
#endif /* DAQ_TASK_H */
/** @} */
