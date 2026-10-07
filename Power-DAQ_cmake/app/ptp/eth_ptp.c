// eth_ptp.c
#include "eth_ptp.h"
#include "stm32_hal.h"
#include "stdio.h"
#include "FreeRTOS.h"
#include "task.h"

/* Subsecond increment per accumulator overflow. The addend sets the overflow rate to 1/SSINC = 50 MHz,
 * so the PTP kernel clock must be at least 50 MHz. */
#define PTP_SSINC_NS    20u

/* Polls of a self-clearing MACTSCR/MACPPSTTNR bit before giving up. Updates take a few PTP clock
 * cycles; this is milliseconds at 100 MHz, so it only trips if the hardware is stuck. */
#define PTP_UPDATE_MAX_POLLS 100000u

/* PPS output: 1 Hz, 100 ms high. Interval and width are counted in PTP clock ticks (SSINC),
 * so the pulses follow the disciplined clock. */
#define PTP_PPS_WIDTH_NS          100000000u
#define PTP_PPS_CMD_START_TRAIN   0x2u
#define PTP_PPS_CMD_STOP_NOW      0x5u
#define PTP_PPS_TRGTMOD_PPS_ONLY  0x3u   /* target time drives PPS only, no interrupt */

#define PTP_MCAST_MACA1LR   0x00191B01u   /* bytes 0-3: 01:1B:19:00 */
#define PTP_MCAST_MACA1HR   0x00000000u   /* bytes 4-5: 00:00 */

/* Peer-delay multicast (01:80:C2:00:00:0E), Pdelay messages only */
#define PTP_MCAST_MACA2LR   0x00C28001u   /* bytes 0-3: 01:80:C2:00 */
#define PTP_MCAST_MACA2HR   0x00000E00u   /* bytes 4-5: 00:0E */

static uint32_t ptp_nominal_addend;
uint32_t g_ptp_update_timeouts;

/* State for ptp_clock_snapshot(). The DAQ converts TIM2 ticks to PTP time using the addend,
 * which is only valid for samples taken after the last rate/phase change, so every completed
 * change records the TIM2 count at which it took effect. ptp_changing is set across each
 * register update so a reader that preempts it sees the snapshot as invalid instead of
 * pairing the old addend with the new time (or vice versa). */
static volatile bool ptp_clock_ready;
static volatile bool ptp_changing;
static uint32_t ptp_current_addend;
static uint32_t ptp_epoch;               /* +1 per init/step: sample timestamps don't span one */
static uint32_t ptp_changed_timer_tick;  /* TIM2->CNT when the last change completed */
static TickType_t ptp_changed_rtos_tick; /* same instant in RTOS ticks, to tell old markers from TIM2 wraps */

/* Call with ptp_changing set; clears it */
static void ptp_change_done(bool stepped, uint32_t addend)
{
  taskENTER_CRITICAL();
  ptp_current_addend = addend;
  if (stepped)
  {
    ptp_epoch++;
  }
  ptp_changed_timer_tick = TIM2->CNT;
  ptp_changed_rtos_tick = xTaskGetTickCount();
  ptp_changing = false;
  taskEXIT_CRITICAL();
}

/* Waits for the self-clearing bit(s) in mask; false (and counted) if they never clear */
static bool ptp_wait_clear(volatile uint32_t *reg, uint32_t mask)
{
  for (uint32_t i = 0; i < PTP_UPDATE_MAX_POLLS; i++)
  {
    if ((*reg & mask) == 0u)
    {
      return true;
    }
  }
  g_ptp_update_timeouts++;
  return false;
}

/* PB5 = ETH1_PPS_OUT (AF10). Until ptp_pps_start() the PPS block is in its reset fixed mode:
 * a one-tick pulse each second of the unsynchronised clock. */
static void ptp_pps_init_pin(void)
{
    hal_gpio_config_t gpio_config;

    HAL_RCC_GPIOB_EnableClock();
    gpio_config.mode        = HAL_GPIO_MODE_ALTERNATE;
    gpio_config.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
    gpio_config.pull        = HAL_GPIO_PULL_NO;
    gpio_config.speed       = HAL_GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_config.alternate   = HAL_GPIO_AF_10;
    HAL_GPIO_Init(HAL_GPIOB, HAL_GPIO_PIN_5, &gpio_config);
}

/* PTP core init sequence per RM0522 p.2239 */
void ptp_core_init(void)
{
    /* addend = 2^32 * (50 MHz / f_ptp): 2^31 at 100 MHz. Derived from the clock tree so a SYSCLK
     * change doesn't silently make the counter run fast or slow. */
    uint32_t ref_hz = HAL_RCC_ETH1PTP_GetKernelClkFreq();
    if (ref_hz < (1000000000u / PTP_SSINC_NS))
    {
        printf("PTP: kernel clock %lu Hz is below %lu Hz, timestamping disabled\r\n",
               (unsigned long)ref_hz, (unsigned long)(1000000000u / PTP_SSINC_NS));
        return;
    }
    ptp_clock_ready = false;
    ptp_nominal_addend = (uint32_t)(((uint64_t)1u << 32) * (1000000000u / PTP_SSINC_NS) / ref_hz);
    printf("PTP: kernel clock %lu Hz, nominal addend 0x%08lX\r\n",
           (unsigned long)ref_hz, (unsigned long)ptp_nominal_addend);

    /* 1. Mask the Timestamp Trigger interrupt (bit 12 of MACIER) */
    ETH1->MACIER &= ~ETH_MACIER_TSIE;

    /* 2. Enable timestamping + select digital rollover (decimal ns) format */
    ETH1->MACTSCR |= ETH_MACTSCR_TSENA | ETH_MACTSCR_TSCTRLSSR;

    /* Enable snapshot for ALL received packets (not just PTP event messages) */
    ETH1->MACTSCR |= ETH_MACTSCR_TSENALL;

    /* Perfect-filter match on PTP multicast */
    ETH1->MACA1LR = PTP_MCAST_MACA1LR;
    ETH1->MACA1HR = PTP_MCAST_MACA1HR | ETH_MACA1HR_AE;   /* AE = address enable, bit 31 */

    /* Perfect-filter match on peer-delay multicast */
    ETH1->MACA2LR = PTP_MCAST_MACA2LR;
    ETH1->MACA2HR = PTP_MCAST_MACA2HR | ETH_MACA2HR_AE;

    /* 3. Program subsecond increment (20 ns per addend overflow) */
    ETH1->MACSSIR = (PTP_SSINC_NS << ETH_MACSSIR_SSINC_Pos);

    /* 4. Fine correction: program Addend, trigger update */
    ETH1->MACTSAR = ptp_nominal_addend;
    ETH1->MACTSCR |= ETH_MACTSCR_TSADDREG;

    /* 5. Wait for the addend update to complete */
    (void)ptp_wait_clear(&ETH1->MACTSCR, ETH_MACTSCR_TSADDREG);

    /* 6. Select Fine Update method */
    ETH1->MACTSCR |= ETH_MACTSCR_TSCFUPDT;

    /* 7. Program initial system time */
    ETH1->MACSTSUR = 0;
    ETH1->MACSTNUR = 0;

    /* 8. Latch the initial time - counter starts running here */
    ETH1->MACTSCR |= ETH_MACTSCR_TSINIT;
    if (ptp_wait_clear(&ETH1->MACTSCR, ETH_MACTSCR_TSINIT))   /* self-clears when done */
    {
        /* Runs before the scheduler starts, so no critical section: taskENTER_CRITICAL here would
         * leave interrupts masked (and the HAL tick stopped) until vTaskStartScheduler() */
        ptp_current_addend = ptp_nominal_addend;
        ptp_epoch++;
        ptp_changed_timer_tick = TIM2->CNT;
        ptp_changed_rtos_tick = xTaskGetTickCount();
        ptp_changing = false;
        ptp_clock_ready = true;
    }

    ptp_pps_init_pin();

    /* 9. MAC RX/TX is enabled by ETH bring-up */
    // ETH1->MACCR |= ETH_MACCR_RE | ETH_MACCR_TE;
}

void ptp_read_time(uint32_t *seconds, uint32_t *nanoseconds)
{
    uint32_t sec;
    uint32_t ns;

    /* Re-read if seconds rolled over between the two reads, else the result is off by 1 s */
    do
    {
        sec = ETH1->MACSTSR;
        ns  = ETH1->MACSTNR & ETH_MACSTNR_TSSS_Msk;
    } while (sec != ETH1->MACSTSR);

    *seconds     = sec;
    *nanoseconds = ns;
}

/* Prints PTP time as HH:MM:SS.ns for debugging. PTP seconds are TAI (~37 s ahead of UTC). */
void ptp_print_time_of_day(void)
{
  uint32_t seconds, ns;
  ptp_read_time(&seconds, &ns);

  uint32_t sec_of_day = seconds % 86400u;
  uint32_t hh = sec_of_day / 3600u;
  uint32_t mm = (sec_of_day % 3600u) / 60u;
  uint32_t ss = sec_of_day % 60u;

  printf("PTP time = %02lu:%02lu:%02lu.%09lu\r\n",
         (unsigned long)hh, (unsigned long)mm, (unsigned long)ss, (unsigned long)ns);
}

uint32_t ptp_get_nominal_addend(void)
{
  return ptp_nominal_addend;
}

bool ptp_set_addend(uint32_t addend)
{
  if (!ptp_clock_ready || (addend == 0u))
  {
    return false;
  }
  if (addend == ptp_current_addend)
  {
    return true;   /* no rate change, so don't invalidate the DAQ's time mapping */
  }
  /* A previous update still in flight would make this write ambiguous */
  if (!ptp_wait_clear(&ETH1->MACTSCR, ETH_MACTSCR_TSADDREG))
  {
    return false;
  }
  ptp_changing = true;
  __DMB();
  ETH1->MACTSAR = addend;
  ETH1->MACTSCR |= ETH_MACTSCR_TSADDREG;
  if (!ptp_wait_clear(&ETH1->MACTSCR, ETH_MACTSCR_TSADDREG))
  {
    return false;   /* leaves ptp_changing set: the rate is unknown, so snapshots stay invalid */
  }
  ptp_change_done(false, addend);
  return true;
}

/* Steps the hardware clock by offset_ns (can be negative). One-shot coarse correction. */
bool ptp_step_time(int64_t offset_ns)
{
  if (!ptp_clock_ready)
  {
    return false;
  }

  /* Negate in unsigned so INT64_MIN doesn't overflow */
  uint64_t abs_ns = (offset_ns < 0) ? (0u - (uint64_t)offset_ns) : (uint64_t)offset_ns;
  uint32_t sec = (uint32_t)(abs_ns / 1000000000ULL);
  uint32_t ns  = (uint32_t)(abs_ns % 1000000000ULL);

  if (offset_ns < 0)
  {
    /* Digital rollover subtract: the MAC adds the fields, so seconds go in as 2^32 - sec and
     * nanoseconds as 1e9 - ns, with ADDSUB set. Same encoding as Linux stmmac
     * (stmmac_hwtstamp.c adjust_systime). Writing the plain magnitude with ADDSUB is wrong. */
    sec = 0u - sec;
    ns  = 1000000000u - ns;
  }

  if (!ptp_wait_clear(&ETH1->MACTSCR, ETH_MACTSCR_TSUPDT))
  {
    return false;
  }
  ptp_changing = true;
  __DMB();
  ETH1->MACSTSUR = sec;
  ETH1->MACSTNUR = ns | (offset_ns < 0 ? ETH_MACSTNUR_ADDSUB : 0u);

  ETH1->MACTSCR |= ETH_MACTSCR_TSUPDT;
  if (!ptp_wait_clear(&ETH1->MACTSCR, ETH_MACTSCR_TSUPDT))
  {
    return false;   /* time is unknown: leave snapshots invalid */
  }
  ptp_change_done(true, ptp_current_addend);
  return true;
}

bool ptp_clock_snapshot(ptp_clock_snapshot_t *snap)
{
  snap->addend = ptp_current_addend;
  snap->epoch = ptp_epoch;
  snap->changed_timer_tick = ptp_changed_timer_tick;
  snap->change_age_ms = (uint32_t)(xTaskGetTickCount() - ptp_changed_rtos_tick) * portTICK_PERIOD_MS;

  /* Seconds/ns/seconds, at most 3 tries: bounded, unlike ptp_read_time(), since the DAQ calls
   * this inside a critical section */
  uint32_t sec = 0u, ns = 0u, again = 1u;
  for (unsigned i = 0; i < 3u; i++)
  {
    sec = ETH1->MACSTSR;
    ns = ETH1->MACSTNR & ETH_MACSTNR_TSSS_Msk;
    again = ETH1->MACSTSR;
    if (sec == again)
    {
      break;
    }
  }
  snap->time_ns = (uint64_t)sec * 1000000000u + ns;
  return ptp_clock_ready && !ptp_changing && (sec == again) && (ns < 1000000000u);
}

void ptp_capture_restarted(void)
{
  /* TIM2 restarted from 0: older markers are meaningless, so treat the change as having happened
   * at the restart, and age it from now */
  ptp_changed_timer_tick = 0u;
  ptp_changed_rtos_tick = xTaskGetTickCount();
}

/* Arms a 1 Hz pulse train starting on a whole second 2 s from now. The train counts ticks and
 * doesn't follow a step of the system time, so call this again after every ptp_step_time(). */
void ptp_pps_start(void)
{
  /* Stop a running train first; only valid in flexible mode (PPSEN0), else the command
   * field is the fixed-mode frequency select */
  if (ETH1->MACPPSCR & ETH_MACPPSCR_PPSEN0_Msk)
  {
    ETH1->MACPPSCR = (ETH1->MACPPSCR & ~ETH_MACPPSCR_PPSCMD_Msk) | PTP_PPS_CMD_STOP_NOW;
    (void)ptp_wait_clear(&ETH1->MACPPSCR, ETH_MACPPSCR_PPSCMD_Msk);
  }

  /* Register values are (ticks - 1) */
  ETH1->MACPPSIR = (1000000000u / PTP_SSINC_NS) - 1u;
  ETH1->MACPPSWR = (PTP_PPS_WIDTH_NS / PTP_SSINC_NS) - 1u;

  uint32_t sec, ns;
  ptp_read_time(&sec, &ns);
  if (!ptp_wait_clear(&ETH1->MACPPSTTNR, ETH_MACPPSTTNR_TRGTBUSY0_Msk))
  {
    printf("PTP: PPS target time busy, not armed\r\n");
    return;
  }
  ETH1->MACPPSTTSR = sec + 2u;
  ETH1->MACPPSTTNR = 0u;

  ETH1->MACPPSCR = ETH_MACPPSCR_PPSEN0_Msk
                 | (PTP_PPS_TRGTMOD_PPS_ONLY << ETH_MACPPSCR_TRGTMODSEL0_Pos)
                 | PTP_PPS_CMD_START_TRAIN;

  printf("PTP: PPS armed, first edge at sec=%lu\r\n", (unsigned long)(sec + 2u));
}
