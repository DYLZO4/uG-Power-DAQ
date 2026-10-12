#ifndef PTP_PROTOCOL_H
#define PTP_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

/* Per-message PTP logging. Off by default: ~10 lines/s ties up the UART and the printing tasks.
 * Build with -DPTP_VERBOSE=1 to enable. */
#ifndef PTP_VERBOSE
#define PTP_VERBOSE 0
#endif
#define PTP_TRACE(...)  do { if (PTP_VERBOSE) { printf(__VA_ARGS__); } } while (0)

/* PTP message types (messageType field, low nibble of byte 0) */
#define PTP_MSGTYPE_SYNC                    0x0U
#define PTP_MSGTYPE_DELAY_REQ               0x1U
#define PTP_MSGTYPE_PDELAY_REQ              0x2U
#define PTP_MSGTYPE_PDELAY_RESP             0x3U
#define PTP_MSGTYPE_FOLLOW_UP               0x8U
#define PTP_MSGTYPE_DELAY_RESP              0x9U
#define PTP_MSGTYPE_PDELAY_RESP_FOLLOW_UP   0xAU
#define PTP_MSGTYPE_ANNOUNCE                0xBU

/* twoStepFlag is bit 1 of the first flagField octet; flags is read big-endian, so that octet is the high byte */
#define PTP_FLAG_TWO_STEP       0x0200U
/* Second flagField octet, set in Announce: currentUtcOffsetValid and ptpTimescale (TAI, not ARB) */
#define PTP_FLAG_UTC_OFFSET_VALID  0x0004U
#define PTP_FLAG_PTP_TIMESCALE     0x0008U

#define PTP_ETHERTYPE_HIGH      0x88U
#define PTP_ETHERTYPE_LOW       0xF7U

#define PTP_MSG_LEN_DELAY_REQ         44U   /* 34-byte header + 10-byte body */
#define PTP_MSG_LEN_PDELAY            54U   /* 34-byte header + 20-byte body, all Pdelay types */
#define PTP_CTRL_DELAY_REQ            0x01U
#define PTP_CTRL_ALL_OTHERS          0x05U  /* controlField for non-legacy message types */
#define PTP_LOG_MSG_INTERVAL_UNUSED   0x7FU  /* per spec, for event-less messages */

/* PTP general multicast MAC (01:1B:19:00:00:00) */
extern const uint8_t PTP_MULTICAST_MAC[6];

/* PTP peer-delay multicast MAC (01:80:C2:00:00:0E) */
extern const uint8_t PTP_PDELAY_MULTICAST_MAC[6];

typedef struct {
  uint8_t id[8];   /* EUI-64 clockIdentity */
} ptp_clock_identity_t;

typedef struct {
  ptp_clock_identity_t clock_identity;
  uint16_t port_number;
} ptp_port_identity_t;

typedef struct {
  uint64_t seconds;      /* lower 48 bits valid */
  uint32_t nanoseconds;
} ptp_timestamp_t;

typedef struct {
  uint8_t  message_type;
  uint8_t  version_ptp;
  uint16_t message_length;
  uint8_t  domain_number;
  uint16_t flags;
  int64_t  correction_ns;   /* correctionField, whole ns */
  uint16_t sequence_id;
  uint8_t  control_field;
  uint8_t  log_message_interval;
  ptp_port_identity_t source_port_identity;
} ptp_header_t;

/* Raw big-endian field readers */
uint16_t ptp_rd_u16(const uint8_t *p);
uint32_t ptp_rd_u32(const uint8_t *p);
uint64_t ptp_rd_u48(const uint8_t *p);
uint64_t ptp_rd_u64(const uint8_t *p);

/* Raw big-endian field writers */
void ptp_wr_u16(uint8_t *p, uint16_t v);
void ptp_wr_u32(uint8_t *p, uint32_t v);
void ptp_wr_u48(uint8_t *p, uint64_t v);

/* Parses the fixed 34-byte PTPv2 common header starting at buf[0] */
void ptp_parse_header(const uint8_t *buf, ptp_header_t *hdr);

/* Writes the 34-byte common header into buf from hdr */
void ptp_write_header(uint8_t *buf, const ptp_header_t *hdr);

/* Parses a 10-byte PTP timestamp (48-bit seconds + 32-bit ns) at buf[0] */
void ptp_parse_timestamp(const uint8_t *buf, ptp_timestamp_t *ts);

/* Writes a 10-byte zeroed timestamp field (used for Delay_Req originTimestamp) */
void ptp_write_zero_timestamp(uint8_t *buf);

/* Parses a 10-byte portIdentity (8-byte clockIdentity + 2-byte portNumber) at buf[0] */
void ptp_parse_port_identity(const uint8_t *buf, ptp_port_identity_t *out);

/* Derives an EUI-64 clockIdentity from a 6-byte MAC (IEEE1588 Annex B) */
void ptp_clock_identity_from_mac(const uint8_t mac[6], ptp_clock_identity_t *out);

/* Converts a parsed timestamp to a signed nanosecond count for offset/delay math */
int64_t ptp_timestamp_to_ns(const ptp_timestamp_t *ts);

void ptp_print_signed_ns(const char *label, int64_t val_ns);

#endif /* PTP_PROTOCOL_H */