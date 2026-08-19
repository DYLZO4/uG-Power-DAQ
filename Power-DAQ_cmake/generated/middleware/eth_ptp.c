// eth_ptp.c
#include "eth_ptp.h"
#include "stm32c5xx_hal.h"   // adjust to your actual device header

#define PTP_SSINC_NS    20u
#define PTP_ADDEND_INIT 0x80000000u

void ptp_core_init(void) //Implementation of PTP core initialization for STM32C5xx (RM0522 p.2239)
{
    /* 1. Mask the Timestamp Trigger interrupt (bit 12 of MACIER) */
    ETH1->MACIER &= ~ETH_MACIER_TSIE;

    /* 2. Enable timestamping + select digital rollover (decimal ns) format */
    ETH1->MACTSCR |= ETH_MACTSCR_TSENA | ETH_MACTSCR_TSCTRLSSR;

    /* Enable snapshot for ALL received packets (not just PTP event messages) */
    ETH1->MACTSCR |= ETH_MACTSCR_TSENALL;

    /* 3. Program subsecond increment based on PTP clock (100 MHz -> 20 ns/tick) */
    ETH1->MACSSIR = (PTP_SSINC_NS << ETH_MACSSIR_SSINC_Pos);

    /* 4. Fine correction: program Addend, trigger update */
    ETH1->MACTSAR = PTP_ADDEND_INIT;
    ETH1->MACTSCR |= ETH_MACTSCR_TSADDREG;

    /* 5. Wait for the addend update to complete */
    while (ETH1->MACTSCR & ETH_MACTSCR_TSADDREG) { }

    /* 6. Select Fine Update method */
    ETH1->MACTSCR |= ETH_MACTSCR_TSCFUPDT;

    /* 7. Program initial system time (e.g. start at zero, or an epoch value) */
    ETH1->MACSTSUR = 0;
    ETH1->MACSTNUR = 0;

    /* 8. Latch the initial time - counter starts running here */
    ETH1->MACTSCR |= ETH_MACTSCR_TSINIT;
    while (ETH1->MACTSCR & ETH_MACTSCR_TSINIT) { }   /* self-clears when done */

    /* 9. Enable MAC RX/TX (only if not already running from your ETH bring-up) */
    // ETH1->MACCR |= ETH_MACCR_RE | ETH_MACCR_TE;
}

void ptp_read_time(uint32_t *seconds, uint32_t *nanoseconds)
{
    *seconds     = ETH1->MACSTSR;
    *nanoseconds = ETH1->MACSTNR;
}