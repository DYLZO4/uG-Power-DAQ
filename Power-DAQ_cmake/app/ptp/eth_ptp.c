// eth_ptp.c
#include "eth_ptp.h"
#include "stm32c5xx_hal.h"
#include "stdio.h"

#define PTP_SSINC_NS    20u
#define PTP_ADDEND_INIT 0x80000000u

#define PTP_MCAST_MACA1LR   0x00191B01u   /* bytes 0-3: 01:1B:19:00 */
#define PTP_MCAST_MACA1HR   0x00000000u   /* bytes 4-5: 00:00 */

/* Peer-delay multicast (01:80:C2:00:00:0E), Pdelay messages only */
#define PTP_MCAST_MACA2LR   0x00C28001u   /* bytes 0-3: 01:80:C2:00 */
#define PTP_MCAST_MACA2HR   0x00000E00u   /* bytes 4-5: 00:0E */

/* PTP core init sequence per RM0522 p.2239 */
void ptp_core_init(void)
{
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

    /* 3. Program subsecond increment based on PTP clock (100 MHz -> 20 ns/tick) */
    ETH1->MACSSIR = (PTP_SSINC_NS << ETH_MACSSIR_SSINC_Pos);

    /* 4. Fine correction: program Addend, trigger update */
    ETH1->MACTSAR = PTP_ADDEND_INIT;
    ETH1->MACTSCR |= ETH_MACTSCR_TSADDREG;

    /* 5. Wait for the addend update to complete */
    while (ETH1->MACTSCR & ETH_MACTSCR_TSADDREG) { }

    /* 6. Select Fine Update method */
    ETH1->MACTSCR |= ETH_MACTSCR_TSCFUPDT;

    /* 7. Program initial system time */
    ETH1->MACSTSUR = 0;
    ETH1->MACSTNUR = 0;

    /* 8. Latch the initial time - counter starts running here */
    ETH1->MACTSCR |= ETH_MACTSCR_TSINIT;
    while (ETH1->MACTSCR & ETH_MACTSCR_TSINIT) { }   /* self-clears when done */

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
  return PTP_ADDEND_INIT;
}

void ptp_set_addend(uint32_t addend)
{
  ETH1->MACTSAR = addend;
  ETH1->MACTSCR |= ETH_MACTSCR_TSADDREG;
  while (ETH1->MACTSCR & ETH_MACTSCR_TSADDREG) { }
}

/* Steps the hardware clock by offset_ns (can be negative). One-shot coarse correction. */
void ptp_step_time(int64_t offset_ns)
{
  uint64_t abs_ns = (offset_ns < 0) ? (uint64_t)(-offset_ns) : (uint64_t)offset_ns;
  uint32_t sec = (uint32_t)(abs_ns / 1000000000ULL);
  uint32_t ns  = (uint32_t)(abs_ns % 1000000000ULL);

  ETH1->MACSTSUR = sec;
  /* ADDSUB assumed at bit 31 (Synopsys convention), not confirmed in RM0522 */
  ETH1->MACSTNUR = ns | (offset_ns < 0 ? (1UL << 31) : 0UL);

  ETH1->MACTSCR |= ETH_MACTSCR_TSUPDT;
  while (ETH1->MACTSCR & ETH_MACTSCR_TSUPDT) { }
}