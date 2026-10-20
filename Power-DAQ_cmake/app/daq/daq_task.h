#ifndef DAQ_TASK_H
#define DAQ_TASK_H
#include <stdint.h>
#include <stdbool.h>
#include "stm32c5xx.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "daq_layout.h"
#ifndef DAQ_BOOT_NEUTRAL_MODE
#define DAQ_BOOT_NEUTRAL_MODE 0 /* set by CMake DAQ_SHIELD_PROFILE */
#endif
#define DAQ_MAX_FRAMES 128U             /* per packet; sizes the pool, so check RAM if raised */
#define DAQ_POOL_SIZE 12U
#define DAQ_FLAG_PTP_LOCKED 1U          /* ptp_servo_is_locked() when the packet was built */
#define DAQ_FLAG_TIME_VALID 2U          /* no PTP rate/phase change during any contributing sample */
#define DAQ_FLAG_APERTURE_CALIBRATED 4U
#define DAQ_FLAG_PTP_TIMESCALE 8U       /* the master announces TAI (ptpTimescale), not ARB */
#define DAQ_FLAG_UTC_OFFSET 16U         /* bits 16..31 hold the master's TAI - UTC (int16 s; 0 on ARB) */
#define DAQ_FLAG_UTC_OFFSET_SHIFT 16U
#define DAQ_FLAG_NEUTRAL 32U           /* VN/IN columns present */
#define DAQ_FLAG_PHASE_NEUTRAL 64U     /* VA/VB/VC are phase-to-neutral */
#define DAQ_FLAG_NEUTRAL_INTERPOLATED 128U

typedef struct {
  GPIO_TypeDef *port;
  uint8_t pin;          /* pin number 0..15, not a HAL bitmask */
  uint8_t channel;      /* ADC input number; valid_pin() checks the port/pin/ADC combination */
  float zero_code;      /* 12-bit code at zero signal */
  float units_per_volt; /* V or A per volt at the pin; the shield's inversion is applied separately */
} daq_input_t;

/* Applied by stopping and re-arming all three ADCs */
typedef struct {
  daq_input_t input[DAQ_CHANNELS]; /* daq_signal_t order */
  daq_neutral_mode_t neutral_mode;
  uint16_t decimation;            /* successive complete raw scans averaged per frame, 1..1020 */
  uint16_t frames_per_packet;     /* 16..128 */
  float reference_volts;          /* measured VREF+ */
  int32_t aperture_ticks;         /* trigger-to-sampling delay, DAQ_TIMER_HZ ticks */
  uint32_t aperture_uncertainty_ns;
  bool aperture_calibrated;       /* set only after an external phase calibration */
} daq_config_t;

/* DAQ2 packet: 128-byte header then frames x channels float32, rows packed at `channels` stride.
 * The payload is 128 + frames * channels * 4 bytes. Column c of frame i was sampled at
 *   first_time_ns + ((i * period_q32_ns) >> 32) + offset_ns[c]
 * (centres of the averaged same-channel samples, PTP/TAI time). Trust the time only with TIME_VALID and
 * PTP_LOCKED; absolute phase also needs aperture calibration. Without UTC_OFFSET, the master
 * hasn't announced a usable TAI - UTC offset yet and consumers apply their own. */
typedef struct {
  uint32_t magic;                /* "DAQ2" */
  uint16_t version;              /* 2 */
  uint16_t header_bytes;         /* 128 */
  uint64_t sequence;             /* per packet built; drops for lack of a slot don't consume one */
  uint64_t first_output_index;   /* frame index since capture start; gaps show dropped data */
  uint64_t first_time_ns;
  uint64_t period_q32_ns;        /* frame period in ns * 2^32 */
  uint16_t decimation;           /* ranks * accumulation: raw conversions per ADC per output frame */
  uint16_t frames;
  uint32_t flags;
  uint32_t ptp_epoch;            /* changes on every PTP step: don't interpolate across one */
  uint32_t uncertainty_ns;       /* mapping + aperture only; excludes PTP, analog and interpolation error */
  uint32_t config_epoch;         /* changes on every capture (re)start */
  uint32_t nominal_raw_hz;       /* per-ADC conversion rate, not per-signal */
  uint16_t channels;             /* 6 or 8 */
  uint8_t ranks;
  uint8_t neutral_mode;
  uint32_t rank_period_ticks;
  uint16_t accumulation;
  uint16_t reserved;
  uint8_t value_ids[DAQ_CHANNELS]; /* daq_signal_t per column, 255 = unused */
  uint32_t offset_ns[DAQ_CHANNELS]; /* sampling offset of each column from the phase voltages */
  uint32_t frame_period_ticks;
  uint32_t reserved_tail[2];     /* pads the header to 128 bytes */
  float values[DAQ_MAX_FRAMES * DAQ_CHANNELS];
} daq_packet_t;

/* Wrapping counters for the DAQStats line; not a coherent snapshot */
typedef struct {
  volatile uint32_t blocks;
  volatile uint32_t dma_errors;
  volatile uint32_t overruns;           /* late DMA completion, ADC overrun, or a ring slot reused before processing */
  volatile uint32_t queue_drops;        /* no free packet slot / ready queue full */
  volatile uint32_t timestamp_invalid;  /* packets built without TIME_VALID */
  volatile uint32_t max_processing_cycles; /* DWT cycles, including preemption */
  volatile uint32_t ready_high_water;
  volatile uint32_t restarts;           /* recoveries after acquisition faults */
  volatile uint32_t stalls;             /* capture running but no block for DAQ_STALL_MS: restarted */
  volatile uint32_t config_errors;
  volatile uint32_t alignment_warmup_scans; /* one raw scan at startup supplies neutral history */
  volatile uint32_t stop_timeouts;      /* ADC/DMA didn't confirm stop: capture stays off until the next config request */
  volatile uint32_t running;
  volatile uint32_t fault;              /* last fault: 1 DMA, 2 overrun, 3 raw queue full, 4 start failed, 5 stall, 7 stop unconfirmed */
  volatile uint32_t task_stack_free_words;
} daq_stats_t;
extern daq_config_t g_daq_config; /* don't edit during capture; use daq_request_config() */
extern daq_stats_t g_daq_stats;
/* The consumer owns a dequeued packet until it calls daq_packet_release() */
extern QueueHandle_t g_daq_ready_queue;

/* Creates the queues and fills the free pool; call once before creating the DAQ/MQTT tasks */
bool daq_pipeline_init(void);
/* Validates and queues a new configuration (a newer request replaces a pending one). The restart
 * is asynchronous: check g_daq_stats.fault and config_epoch to see whether it took. */
bool daq_request_config(const daq_config_t *config);
/* Raw scans averaged for the frame rate nearest target_hz (30 kHz -> 26 six-channel, 17 eight) */
uint16_t daq_decimation_for_rate(uint32_t target_hz, daq_neutral_mode_t mode);
/* Shield defaults (nominal schematic gains, ~30 kHz) for daq_request_config() */
void daq_shield_config(daq_config_t *config, daq_neutral_mode_t mode);
/* Returns a slot to the pool. Exactly once per dequeued packet, from task context. */
void daq_packet_release(daq_packet_t *packet);
void daq_task_run(void *pvParameters);
/* Once a second: DAQ, MQTT and network counters on the UART */
void daq_debug_task_run(void *pvParameters);
#endif /* DAQ_TASK_H */
