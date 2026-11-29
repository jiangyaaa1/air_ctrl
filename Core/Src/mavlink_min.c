#include "mavlink_decode.h"
#include <string.h>

static uint16_t accumulate(uint16_t crc, uint8_t b)
{
  uint8_t tmp = b ^ (uint8_t)crc;
  tmp ^= (uint8_t)(tmp << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^
                    ((uint16_t)tmp << 3) ^ (tmp >> 4));
}

uint16_t mav_crc_extra(uint32_t id)
{
  const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(id);
  return entry ? entry->crc_extra : MAV_CRC_UNKNOWN;
}

int mav_decode_native(const MavMessage *message, mavlink_message_t *native)
{
  if (!message || !native) return 0;
  const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(message->msgid);
  if (!entry || message->len < entry->min_msg_len) return 0;
  memset(native, 0, sizeof(*native));
  native->magic = MAVLINK_STX;
  native->msgid = message->msgid;
  native->sysid = message->sysid;
  native->compid = message->compid;
  native->len = message->len;
  memcpy(_MAV_PAYLOAD_NON_CONST(native), message->payload, message->len);
  return 1;
}

int mav_decode_odometry(const MavMessage *message, mavlink_odometry_t *odometry)
{
  mavlink_message_t native;
  if (!message || !odometry || message->msgid != MAVLINK_MSG_ID_ODOMETRY ||
      !mav_decode_native(message, &native)) return 0;
  mavlink_msg_odometry_decode(&native, odometry);
  return 1;
}

void mav_parser_init(MavParser *p) { memset(p, 0, sizeof(*p)); }

enum { MAV_PARSE_SKIP = 13 };

/* Receive the complete 255-byte payload and validate the Common CRC table.
   Unknown IDs cannot be CRC-validated and are not delivered. Unsupported
   incompatibility flags/signatures are consumed in full, never trusted. */
int mav_parse_byte(MavParser *p, uint8_t b, MavMessage *out)
{
  if (p->state == MAV_PARSE_SKIP) {
    if (--p->skip_remaining == 0u) p->state = 0;
    return 0;
  }
  if (p->state == 0) {
    if (b == 0xFE || b == 0xFD) {
      p->v2 = b == 0xFD; p->state = 1; p->crc = 0xFFFF;
    }
    return 0;
  }
  if (p->state == 1) {
    p->len = b;
    p->index = 0; p->crc = accumulate(p->crc, b); p->state = 2; return 0;
  }
  if (p->state >= 2 && p->state <= 5) {
    p->crc = accumulate(p->crc, b);
    if (!p->v2) {
      if (p->state == 2) p->seq = b;
      if (p->state == 3) p->sysid = b;
      if (p->state == 4) p->compid = b;
      if (p->state == 5) p->msgid = b;
    } else {
      if (p->state == 2 && b != 0u) {
        /* V2 after incompat_flags: seven header bytes, payload, two CRC
           bytes and, if flagged, the complete 13-byte signature. Signed
           frames remain untrusted and are never delivered to the caller. */
        p->skip_remaining = (uint16_t)p->len + 9u + ((b & 1u) ? 13u : 0u);
        p->state = MAV_PARSE_SKIP;
        return 0;
      }
      if (p->state == 4) p->seq = b;
      if (p->state == 5) p->sysid = b;
    }
    ++p->state;
    if (p->state == 6) {
      if (p->v2) p->state = 9;
      else if (p->len == 0) p->state = 7;
    }
    return 0;
  }
  if (p->state >= 9 && p->state <= 12) {
    p->crc = accumulate(p->crc, b);
    if (p->state == 9) p->compid = b;
    if (p->state == 10) p->msgid = b;
    if (p->state == 11) p->msgid |= (uint32_t)b << 8;
    if (p->state == 12) p->msgid |= (uint32_t)b << 16;
    ++p->state;
    if (p->state == 13) p->state = p->len == 0 ? 7 : 6;
    return 0;
  }
  if (p->state == 6) {
    p->payload[p->index++] = b;
    p->crc = accumulate(p->crc, b);
    if (p->index == p->len) p->state = 7;
    return 0;
  }
  if (p->state == 7) { p->ck_low = b; p->state = 8; return 0; }
  if (p->state == 8) {
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(p->msgid);
    uint8_t base_len = entry ? entry->min_msg_len : 0u;
    /* Supported messages all have a payload. MAVLink 2 must retain its first
       byte even when every field is zero; length zero is not tail trimming. */
    int valid = entry && base_len &&
      (p->v2 ? p->len != 0u : p->len >= base_len) &&
      (uint16_t)(p->ck_low | ((uint16_t)b << 8)) == accumulate(p->crc, entry->crc_extra);
    p->state = 0;
    if (valid) {
      out->sysid = p->sysid; out->compid = p->compid;
      out->msgid = p->msgid; out->len = p->len;
      /* Verify the original wire bytes before restoring omitted zero fields.
         Clear the complete destination so short frames cannot inherit a
         previous payload. Preserve all received extension bytes up to 255. */
      memset(out->payload, 0, sizeof(out->payload));
      memcpy(out->payload, p->payload, p->len);
      if (p->v2 && out->len < base_len) out->len = base_len;
      return 1;
    }
  }
  return 0;
}

uint16_t mav_pack_v1(uint8_t *out, uint8_t seq, uint8_t sysid,
                     uint8_t compid, uint8_t msgid, const uint8_t *payload,
                     uint8_t len, uint8_t extra)
{
  uint16_t crc = 0xFFFF;
  uint16_t i;
  out[0] = 0xFE; out[1] = len; out[2] = seq;
  out[3] = sysid; out[4] = compid; out[5] = msgid;
  memcpy(out + 6, payload, len);
  for (i = 1; i < (uint16_t)(6 + len); ++i) crc = accumulate(crc, out[i]);
  crc = accumulate(crc, extra);
  out[6 + len] = (uint8_t)crc; out[7 + len] = (uint8_t)(crc >> 8);
  return (uint16_t)(len + 8);
}

void mav_put_u16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
void mav_put_u64(uint8_t *p, uint64_t v) {
  for (unsigned i=0;i<8;++i) p[i]=(uint8_t)(v>>(8*i));
}
uint64_t mav_get_u64(const uint8_t *p) {
  uint64_t v=0; for(unsigned i=0;i<8;++i) v|=(uint64_t)p[i]<<(8*i); return v;
}
uint16_t mav_pack_v2(uint8_t *out,uint8_t seq,uint8_t sysid,uint8_t compid,
                    uint32_t id,const uint8_t *p,uint8_t len,uint8_t extra) {
  uint16_t crc=0xffff;
  if (id > 0xFFFFFFu) return 0;
  out[0]=0xfd;out[1]=len;out[2]=out[3]=0;out[4]=seq;
  out[5]=sysid;out[6]=compid;out[7]=(uint8_t)id;
  out[8]=(uint8_t)(id>>8);out[9]=(uint8_t)(id>>16);
  memcpy(out+10,p,len);
  for(unsigned i=1;i<(unsigned)len+10;++i) crc=accumulate(crc,out[i]);
  crc=accumulate(crc,extra);
  out[len+10]=(uint8_t)crc;out[len+11]=(uint8_t)(crc>>8);
  return (uint16_t)(len+12);
}
void mav_put_u32(uint8_t *p, uint32_t v) {
  p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
void mav_put_float(uint8_t *p, float v) {
  uint32_t bits; memcpy(&bits, &v, 4); mav_put_u32(p, bits);
}
uint16_t mav_get_u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1]<<8)); }
uint32_t mav_get_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
float mav_get_float(const uint8_t *p) {
  uint32_t bits = mav_get_u32(p); float v; memcpy(&v, &bits, 4); return v;
}
