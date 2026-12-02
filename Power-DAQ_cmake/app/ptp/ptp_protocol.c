/**
 * @file ptp_protocol.c
 * @brief PTPv2 wire-format helpers; see ptp_protocol.h.
 */
#include "ptp_protocol.h"
#include <string.h>
#include <stdio.h>

const uint8_t PTP_MULTICAST_MAC[6] = { 0x01, 0x1B, 0x19, 0x00, 0x00, 0x00 };
const uint8_t PTP_PDELAY_MULTICAST_MAC[6] = { 0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E };

uint16_t ptp_rd_u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }

uint32_t ptp_rd_u32(const uint8_t *p)
{
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

uint64_t ptp_rd_u48(const uint8_t *p)
{
  uint64_t v = 0;
  for (int i = 0; i < 6; i++) { v = (v << 8) | p[i]; }
  return v;
}

uint64_t ptp_rd_u64(const uint8_t *p)
{
  uint64_t v = 0;
  for (int i = 0; i < 8; i++) { v = (v << 8) | p[i]; }
  return v;
}

void ptp_wr_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

void ptp_wr_u32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

void ptp_wr_u48(uint8_t *p, uint64_t v)
{
  for (int i = 5; i >= 0; i--) { p[i] = (uint8_t)v; v >>= 8; }
}

void ptp_parse_header(const uint8_t *buf, ptp_header_t *hdr)
{
  hdr->message_type  = buf[0] & 0x0FU;
  hdr->version_ptp    = buf[1] & 0x0FU;
  hdr->message_length = ptp_rd_u16(&buf[2]);
  hdr->domain_number  = buf[4];
  hdr->flags          = ptp_rd_u16(&buf[6]);

  /* correctionField is 2^-16 ns fixed point; drop sub-ns bits.
   * Relies on arithmetic signed right shift (true on ARM GCC). */
  hdr->correction_ns = (int64_t)ptp_rd_u64(&buf[8]) >> 16;

  /* sourcePortIdentity: bytes 20-27 clockIdentity, 28-29 portNumber */
  for (int i = 0; i < 8; i++) { hdr->source_port_identity.clock_identity.id[i] = buf[20 + i]; }
  hdr->source_port_identity.port_number = ptp_rd_u16(&buf[28]);

  hdr->sequence_id    = ptp_rd_u16(&buf[30]);
  hdr->control_field   = buf[32];
  hdr->log_message_interval = buf[33];
}

void ptp_write_header(uint8_t *buf, const ptp_header_t *hdr)
{
  buf[0] = hdr->message_type & 0x0FU;   /* transportSpecific nibble left as 0 */
  buf[1] = hdr->version_ptp & 0x0FU;    /* reserved nibble left as 0 */
  ptp_wr_u16(&buf[2], hdr->message_length);
  buf[4] = hdr->domain_number;
  buf[5] = 0;                            /* reserved */
  ptp_wr_u16(&buf[6], hdr->flags);
  memset(&buf[8], 0, 8);                 /* correctionField - slave leaves as 0 */
  memset(&buf[16], 0, 4);                /* reserved */
  memcpy(&buf[20], hdr->source_port_identity.clock_identity.id, 8);
  ptp_wr_u16(&buf[28], hdr->source_port_identity.port_number);
  ptp_wr_u16(&buf[30], hdr->sequence_id);
  buf[32] = hdr->control_field;
  buf[33] = hdr->log_message_interval;
}

void ptp_parse_timestamp(const uint8_t *buf, ptp_timestamp_t *ts)
{
  ts->seconds     = ptp_rd_u48(&buf[0]);
  ts->nanoseconds = ptp_rd_u32(&buf[6]);
}

void ptp_write_zero_timestamp(uint8_t *buf)
{
  memset(buf, 0, 10);  /* 6 bytes seconds + 4 bytes nanoseconds, all zero */
}

void ptp_parse_port_identity(const uint8_t *buf, ptp_port_identity_t *out)
{
  memcpy(out->clock_identity.id, buf, 8);
  out->port_number = ptp_rd_u16(&buf[8]);
}

void ptp_clock_identity_from_mac(const uint8_t mac[6], ptp_clock_identity_t *out)
{
  out->id[0] = mac[0];
  out->id[1] = mac[1];
  out->id[2] = mac[2];
  out->id[3] = 0xFF;
  out->id[4] = 0xFE;
  out->id[5] = mac[3];
  out->id[6] = mac[4];
  out->id[7] = mac[5];
}

int64_t ptp_timestamp_to_ns(const ptp_timestamp_t *ts)
{
  return ((int64_t)ts->seconds * 1000000000LL) + (int64_t)ts->nanoseconds;
}

void ptp_print_signed_ns(const char *label, int64_t val_ns)
{
  uint64_t abs_ns = (val_ns < 0) ? (uint64_t)(-val_ns) : (uint64_t)val_ns;
  printf("%s%s%lu.%09lu s\r\n", label, (val_ns < 0) ? "-" : "",
         (uint32_t)(abs_ns / 1000000000ULL), (uint32_t)(abs_ns % 1000000000ULL));
}