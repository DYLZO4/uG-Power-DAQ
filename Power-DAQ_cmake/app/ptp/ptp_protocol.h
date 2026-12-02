/**
 * @file ptp_protocol.h
 * @brief PTPv2 (IEEE 1588-2008) wire format: constants, types, and field/header (de)serialisation.
 */
#ifndef PTP_PROTOCOL_H
#define PTP_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

#ifndef PTP_VERBOSE
/**
 * @brief Per-message PTP logging.
 *
 * Off by default: ~10 lines/s ties up the UART and the printing tasks. Build with -DPTP_VERBOSE=1
 * to enable.
 */
#define PTP_VERBOSE 0
#endif
/** @brief printf() only when PTP_VERBOSE is set. */
#define PTP_TRACE(...)  do { if (PTP_VERBOSE) { printf(__VA_ARGS__); } } while (0)

/** @name Message types
 *  messageType field, low nibble of byte 0.
 *  @{ */
#define PTP_MSGTYPE_SYNC                    0x0U   /**< Sync */
#define PTP_MSGTYPE_DELAY_REQ               0x1U   /**< Delay_Req */
#define PTP_MSGTYPE_PDELAY_REQ              0x2U   /**< Pdelay_Req */
#define PTP_MSGTYPE_PDELAY_RESP             0x3U   /**< Pdelay_Resp */
#define PTP_MSGTYPE_FOLLOW_UP               0x8U   /**< Follow_Up */
#define PTP_MSGTYPE_DELAY_RESP              0x9U   /**< Delay_Resp */
#define PTP_MSGTYPE_PDELAY_RESP_FOLLOW_UP   0xAU   /**< Pdelay_Resp_Follow_Up */
#define PTP_MSGTYPE_ANNOUNCE                0xBU   /**< Announce */
/** @} */

/** @name flagField bits
 *  flags is read big-endian, so the first flagField octet is the high byte.
 *  @{ */
/** @brief twoStepFlag, bit 1 of the first flagField octet. */
#define PTP_FLAG_TWO_STEP       0x0200U
/** @brief currentUtcOffsetValid, second flagField octet; set in Announce. */
#define PTP_FLAG_UTC_OFFSET_VALID  0x0004U
/** @brief ptpTimescale (TAI, not ARB), second flagField octet; set in Announce. */
#define PTP_FLAG_PTP_TIMESCALE     0x0008U
/** @} */

#define PTP_ETHERTYPE_HIGH      0x88U   /**< PTP EtherType (0x88F7), high byte */
#define PTP_ETHERTYPE_LOW       0xF7U   /**< PTP EtherType (0x88F7), low byte */

#define PTP_MSG_LEN_DELAY_REQ         44U   /**< 34-byte header + 10-byte body */
#define PTP_MSG_LEN_PDELAY            54U   /**< 34-byte header + 20-byte body, all Pdelay types */
#define PTP_CTRL_DELAY_REQ            0x01U /**< controlField for Delay_Req */
#define PTP_CTRL_ALL_OTHERS          0x05U  /**< controlField for non-legacy message types */
#define PTP_LOG_MSG_INTERVAL_UNUSED   0x7FU  /**< logMessageInterval per spec, for event-less messages */

/** @brief PTP general multicast MAC (01:1B:19:00:00:00). */
extern const uint8_t PTP_MULTICAST_MAC[6];

/** @brief PTP peer-delay multicast MAC (01:80:C2:00:00:0E). */
extern const uint8_t PTP_PDELAY_MULTICAST_MAC[6];

/** @brief clockIdentity. */
typedef struct {
  uint8_t id[8];   /**< EUI-64 clockIdentity */
} ptp_clock_identity_t;

/** @brief portIdentity: a clock and one of its ports. */
typedef struct {
  ptp_clock_identity_t clock_identity;  /**< Clock the port belongs to */
  uint16_t port_number;                 /**< Port number, from 1 */
} ptp_port_identity_t;

/** @brief A PTP Timestamp (48-bit seconds + 32-bit nanoseconds). */
typedef struct {
  uint64_t seconds;      /**< Lower 48 bits valid */
  uint32_t nanoseconds;  /**< 0..999999999 */
} ptp_timestamp_t;

/** @brief Parsed PTPv2 common header. */
typedef struct {
  uint8_t  message_type;           /**< PTP_MSGTYPE_* */
  uint8_t  version_ptp;            /**< versionPTP, 2 */
  uint16_t message_length;         /**< Total message length in bytes, header included */
  uint8_t  domain_number;          /**< domainNumber */
  uint16_t flags;                  /**< flagField, big-endian; see PTP_FLAG_* */
  int64_t  correction_ns;          /**< correctionField, whole ns */
  uint16_t sequence_id;            /**< sequenceId */
  uint8_t  control_field;          /**< controlField */
  uint8_t  log_message_interval;   /**< logMessageInterval */
  ptp_port_identity_t source_port_identity;  /**< sourcePortIdentity */
} ptp_header_t;

/** @name Big-endian field readers
 *  @{ */
/** @brief Reads a big-endian 16-bit field. @param p Start of the field. @return The value. */
uint16_t ptp_rd_u16(const uint8_t *p);
/** @brief Reads a big-endian 32-bit field. @param p Start of the field. @return The value. */
uint32_t ptp_rd_u32(const uint8_t *p);
/** @brief Reads a big-endian 48-bit field. @param p Start of the field. @return The value. */
uint64_t ptp_rd_u48(const uint8_t *p);
/** @brief Reads a big-endian 64-bit field. @param p Start of the field. @return The value. */
uint64_t ptp_rd_u64(const uint8_t *p);
/** @} */

/** @name Big-endian field writers
 *  @{ */
/** @brief Writes a big-endian 16-bit field. @param p Start of the field. @param v Value. */
void ptp_wr_u16(uint8_t *p, uint16_t v);
/** @brief Writes a big-endian 32-bit field. @param p Start of the field. @param v Value. */
void ptp_wr_u32(uint8_t *p, uint32_t v);
/** @brief Writes a big-endian 48-bit field. @param p Start of the field. @param v Value; only the low 48 bits are written. */
void ptp_wr_u48(uint8_t *p, uint64_t v);
/** @} */

/**
 * @brief Parses the fixed 34-byte PTPv2 common header.
 * @param buf      Start of the PTP message.
 * @param[out] hdr Parsed header; correctionField is truncated to whole ns.
 */
void ptp_parse_header(const uint8_t *buf, ptp_header_t *hdr);

/**
 * @brief Writes the 34-byte common header.
 *
 * transportSpecific and correctionField are written as 0.
 *
 * @param[out] buf At least 34 bytes.
 * @param hdr      Header to write.
 */
void ptp_write_header(uint8_t *buf, const ptp_header_t *hdr);

/**
 * @brief Parses a 10-byte PTP timestamp (48-bit seconds + 32-bit ns).
 * @param buf     Start of the timestamp.
 * @param[out] ts Parsed timestamp.
 */
void ptp_parse_timestamp(const uint8_t *buf, ptp_timestamp_t *ts);

/**
 * @brief Writes a 10-byte zeroed timestamp field (used for Delay_Req originTimestamp).
 * @param[out] buf At least 10 bytes.
 */
void ptp_write_zero_timestamp(uint8_t *buf);

/**
 * @brief Parses a 10-byte portIdentity (8-byte clockIdentity + 2-byte portNumber).
 * @param buf      Start of the portIdentity.
 * @param[out] out Parsed identity.
 */
void ptp_parse_port_identity(const uint8_t *buf, ptp_port_identity_t *out);

/**
 * @brief Derives an EUI-64 clockIdentity from a 6-byte MAC (IEEE 1588 Annex B): inserts FF:FE in the middle.
 * @param mac      Station MAC address.
 * @param[out] out Derived clockIdentity.
 */
void ptp_clock_identity_from_mac(const uint8_t mac[6], ptp_clock_identity_t *out);

/**
 * @brief Converts a parsed timestamp to a signed nanosecond count for offset/delay math.
 * @param ts Timestamp to convert.
 * @return seconds * 1e9 + nanoseconds.
 */
int64_t ptp_timestamp_to_ns(const ptp_timestamp_t *ts);

/**
 * @brief Prints a signed ns value as seconds with 9 decimals, e.g. "label-0.000001234 s".
 *
 * newlib-nano printf has no %lld, so this splits the value into 32-bit parts.
 *
 * @param label  Printed before the value.
 * @param val_ns Value in ns.
 */
void ptp_print_signed_ns(const char *label, int64_t val_ns);

#endif /* PTP_PROTOCOL_H */
