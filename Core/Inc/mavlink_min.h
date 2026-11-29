#ifndef MAVLINK_MIN_H
#define MAVLINK_MIN_H

#include <stdint.h>

#define MAV_MAX_PAYLOAD_LEN 255u
#define MAV_CRC_UNKNOWN 256u

/* MAVLink Common framing; application handlers choose which messages drive
   flight. MAVLink 2 message IDs use all 24 wire bits. */
typedef struct {
  uint32_t msgid;
  /* len is the payload byte count received on the wire, used for the CRC. */
  uint8_t state, len, index, seq, sysid, compid, ck_low, v2;
  uint16_t crc;
  /* Consume ignored frames to their wire boundary, including signed tails. */
  uint16_t skip_remaining;
  uint8_t payload[MAV_MAX_PAYLOAD_LEN];
} MavParser;

typedef struct {
  uint32_t msgid;
  /* MAVLink 2 len includes restored zero-tail base fields. MAVLink 1 keeps
     its wire length so application length checks still reject short frames. */
  uint8_t sysid, compid, len;
  uint8_t payload[MAV_MAX_PAYLOAD_LEN];
} MavMessage;

void mav_parser_init(MavParser *p);
int mav_parse_byte(MavParser *p, uint8_t byte, MavMessage *out);
uint16_t mav_pack_v1(uint8_t *out, uint8_t seq, uint8_t sysid,
                     uint8_t compid, uint8_t msgid, const uint8_t *payload,
                     uint8_t len, uint8_t crc_extra);
/* CRC extra zero is valid; MAV_CRC_UNKNOWN means an unregistered ID. */
uint16_t mav_crc_extra(uint32_t msgid);
void mav_put_u16(uint8_t *p, uint16_t value);
void mav_put_u32(uint8_t *p, uint32_t value);
void mav_put_u64(uint8_t *p, uint64_t value);
uint64_t mav_get_u64(const uint8_t *p);
uint16_t mav_pack_v2(uint8_t *out, uint8_t seq, uint8_t sysid,
                     uint8_t compid, uint32_t msgid, const uint8_t *payload,
                     uint8_t len, uint8_t crc_extra);
void mav_put_float(uint8_t *p, float value);
uint16_t mav_get_u16(const uint8_t *p);
uint32_t mav_get_u32(const uint8_t *p);
float mav_get_float(const uint8_t *p);

#endif
