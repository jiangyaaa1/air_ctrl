#include "mavlink_decode.h"
#include "mavlink_log.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t heartbeat[32];
static uint16_t heartbeat_len;

static void feed_ignored(MavParser *parser, const uint8_t *bytes, unsigned count)
{
  MavMessage out;
  for (unsigned i = 0; i < count; ++i)
    assert(!mav_parse_byte(parser, bytes[i], &out));
}

static void expect_heartbeat(MavParser *parser)
{
  MavMessage out;
  unsigned accepted = 0;
  for (unsigned i = 0; i < heartbeat_len; ++i) {
    if (!mav_parse_byte(parser, heartbeat[i], &out)) continue;
    assert(i == heartbeat_len - 1u);
    assert(out.msgid == 0 && out.sysid == 1 && out.compid == 1);
    assert(out.len == 9 && out.payload[5] == 12);
    ++accepted;
  }
  assert(accepted == 1 && parser->state == 0);
}

static void ignored_packet_boundaries(void)
{
  uint8_t payload[255], wire[280];
  memset(payload, 0xFD, sizeof(payload));
  /* Even a complete heartbeat inside an ignored payload is only data. */
  memcpy(payload + 10, heartbeat, heartbeat_len);
  payload[sizeof(payload) - 4u] = 0xFD;
  payload[sizeof(payload) - 3u] = 50;
  for (unsigned v2 = 0; v2 <= 1; ++v2) {
    for (unsigned length = 0; length <= 255; ++length) {
      MavParser parser;
      mav_parser_init(&parser);
      /* ID 255 is not registered in Common. Exercise unknown framing without
         assigning a guessed CRC extra or scanning its payload for heartbeats. */
      unsigned n = v2 ? mav_pack_v2(wire, 0xFD, 1, 1, 255, payload, length, 223) :
                        mav_pack_v1(wire, 0xFE, 1, 1, 255, payload, length, 223);
      feed_ignored(&parser, wire, n);
      expect_heartbeat(&parser);
      /* A bad CRC in the ignored packet must not damage the next frame. */
      wire[n - 1u] ^= 1u;
      feed_ignored(&parser, wire, n);
      expect_heartbeat(&parser);
    }
  }
}

static void unsupported_v2_flags(void)
{
  uint8_t payload[255], wire[280];
  memset(payload, 0xFE, sizeof(payload));
  memcpy(payload + 10, heartbeat, heartbeat_len);
  for (unsigned flags = 1; flags <= 3; ++flags) {
    for (unsigned length = 0; length <= 255; ++length) {
      MavParser parser;
      mav_parser_init(&parser);
      unsigned n = mav_pack_v2(wire, 0xFD, 1, 1, 0, payload, length, 50);
      /* These are discard/framing tests, not signature authentication.
         Signed frames add exactly 13 bytes after the CRC. */
      wire[2] = flags;
      if (flags & 1u) {
        memset(wire + n, 0xFD, 13);
        wire[n + 1u] = 50;
        n += 13;
      }
      feed_ignored(&parser, wire, n);
      expect_heartbeat(&parser);
    }
  }
}

static void supported_extension_and_crc(void)
{
  uint8_t payload[64] = {0}, wire[80];
  MavParser parser;
  MavMessage out;
  mav_parser_init(&parser);
  payload[63] = 0xFD;
  unsigned n = mav_pack_v2(wire, 1, 1, 1, 105, payload, 64, 93);
  unsigned accepted = 0;
  for (unsigned i = 0; i < n; ++i) {
    if (!mav_parse_byte(&parser, wire[i], &out)) continue;
    assert(i == n - 1 && out.msgid == 105 && out.len == 64);
    assert(!memcmp(out.payload, payload, 64));
    ++accepted;
  }
  assert(accepted == 1);
  expect_heartbeat(&parser);
  wire[n - 1u] ^= 1;
  feed_ignored(&parser, wire, n);
  expect_heartbeat(&parser);
  /* MAVLink 2 trailing zero fields are still restored for known messages. */
  n = mav_pack_v2(wire, 1, 1, 1, 30, payload, 1, 39);
  accepted = 0;
  for (unsigned i = 0; i < n; ++i)
    if (mav_parse_byte(&parser, wire[i], &out)) ++accepted;
  assert(accepted == 1 && out.len == 28);
  for (unsigned i = 0; i < 28; ++i) assert(out.payload[i] == 0);
}

static MavMessage parse_one(MavParser *parser, const uint8_t *wire, unsigned n)
{
  MavMessage out;
  unsigned count = 0;
  for (unsigned i = 0; i < n; ++i) {
    if (!mav_parse_byte(parser, wire[i], &out)) continue;
    assert(i == n - 1);
    ++count;
  }
  assert(count == 1 && parser->state == 0);
  return out;
}

static void full_payload_and_decoders(void)
{
  uint8_t payload[255], wire[280];
  MavParser parser;
  mav_parser_init(&parser);
  for (unsigned i = 0; i < sizeof(payload); ++i) payload[i] = (uint8_t)i;
  memcpy(payload + 10, heartbeat, heartbeat_len);
  for (unsigned length = 1; length <= 255; ++length) {
    unsigned n = mav_pack_v2(wire, 3, 1, 1, 131, payload, length, 223);
    MavMessage out = parse_one(&parser, wire, n);
    assert(out.msgid == 131 && out.len == 255 && parser.len == length);
    assert(!memcmp(out.payload, payload, length));
    for (unsigned i = length; i < 255; ++i) assert(out.payload[i] == 0);
    expect_heartbeat(&parser);
    wire[n - 1] ^= 1;
    feed_ignored(&parser, wire, n);
    expect_heartbeat(&parser);
  }
  unsigned n = mav_pack_v1(wire, 3, 1, 1, 131, payload, 255, 223);
  MavMessage out = parse_one(&parser, wire, n);
  mavlink_message_t native;
  mavlink_encapsulated_data_t image;
  assert(mav_decode_native(&out, &native));
  mavlink_msg_encapsulated_data_decode(&native, &image);
  assert(image.seqnr == mav_get_u16(payload));
  assert(!memcmp(image.data, payload + 2, 253));
  expect_heartbeat(&parser);

  memset(payload, 0, sizeof(payload));
  mav_put_u64(payload, 16000000);
  mav_put_float(payload + 8, 1.25f); mav_put_float(payload + 12, -2.5f);
  mav_put_float(payload + 16, -1); mav_put_float(payload + 20, 1);
  mav_put_float(payload + 36, .5f); mav_put_float(payload + 56, -.25f);
  mav_put_float(payload + 60, .125f); mav_put_float(payload + 224, .25f);
  payload[228] = 1; payload[229] = 12; payload[230] = 3;
  payload[231] = 2; payload[232] = 100;
  n = mav_pack_v2(wire, 4, 1, 1, 331, payload, 233, 91);
  out = parse_one(&parser, wire, n);
  mavlink_odometry_t odom;
  assert(out.msgid == 331 && out.len == 233 && mav_decode_odometry(&out, &odom));
  assert(odom.time_usec == 16000000 && odom.x == 1.25f && odom.y == -2.5f);
  assert(odom.z == -1 && odom.q[0] == 1 && odom.vx == .5f && odom.yawspeed == -.25f);
  assert(odom.pose_covariance[0] == .125f && odom.velocity_covariance[20] == .25f);
  assert(odom.frame_id == 1 && odom.child_frame_id == 12 && odom.quality == 100);
  assert(odom.reset_counter == 3 && odom.estimator_type == 2);
  expect_heartbeat(&parser);
  /* No byte aliasing: ID 331 must never be handled as ID 75. */
  assert(mav_crc_extra(331) == 91 && mav_crc_extra(0x100014Bu) == MAV_CRC_UNKNOWN);
  n = mav_pack_v2(wire, 5, 1, 1, 331, payload, 230, 91);
  out = parse_one(&parser, wire, n);
  assert(mav_decode_odometry(&out, &odom));
  assert(odom.reset_counter == 0 && odom.estimator_type == 0 && odom.quality == 0);
  expect_heartbeat(&parser);
  n = mav_pack_v2(wire, 6, 1, 1, 0x01014Bu, payload, 233, 91);
  feed_ignored(&parser, wire, n);
  assert(parser.msgid == 0x01014Bu);
  expect_heartbeat(&parser);
  /* An additional long Common message uses its generated typed decoder. */
  memset(payload, 0, sizeof(payload));
  mav_put_u64(payload, 0x123456789ABCDEF0ULL);
  mav_put_u32(payload + 16, 0x01020304);
  payload[77] = 42;
  n = mav_pack_v2(wire, 7, 1, 1, 148, payload, 78, 178);
  out = parse_one(&parser, wire, n);
  mavlink_autopilot_version_t version;
  assert(mav_decode_native(&out, &native));
  mavlink_msg_autopilot_version_decode(&native, &version);
  assert(version.capabilities == 0x123456789ABCDEF0ULL);
  assert(version.flight_sw_version == 0x01020304 && version.uid2[17] == 42);
  expect_heartbeat(&parser);
}

static void full_payload_log(void)
{
  MavParser parser;
  uint8_t payload[255], wire[280];
  memset(payload, 0xFD, sizeof(payload));
  unsigned n = mav_pack_v2(wire, 7, 1, 1, 131, payload, 255, 223);
  mav_parser_init(&parser);
  MavMessage out = parse_one(&parser, wire, n);
  mavlog_init(123);
  mavlog_parsed(&out, &parser, 1000);
  assert(g_mavlog_state.parsed_frames == 1 && g_mavlog_state.committed == 280);
  assert(g_mavlog_buffer[4] == MAVLOG_PARSED_EXT);
  assert(g_mavlog_buffer[6] == 8 && g_mavlog_buffer[7] == 1); /* 264 bytes */
  assert(g_mavlog_buffer[20] == 131 && g_mavlog_buffer[23] == 255);
  for (unsigned i = 0; i < 255; ++i) assert(g_mavlog_buffer[25 + i] == 0xFD);
  out.msgid = 331;out.len = 233;
  mavlog_init(123);mavlog_parsed(&out, &parser, 1000);
  assert(g_mavlog_buffer[20] == 0x4B && g_mavlog_buffer[21] == 1);
}

int main(void)
{
  uint8_t p[9] = {0};
  p[4] = 2; p[5] = 12; p[6] = 128; p[7] = 4; p[8] = 3;
  for (unsigned v2 = 0; v2 <= 1; ++v2) {
    heartbeat_len = v2 ? mav_pack_v2(heartbeat, 1, 1, 1, 0, p, sizeof(p), 50) :
                         mav_pack_v1(heartbeat, 1, 1, 1, 0, p, sizeof(p), 50);
    ignored_packet_boundaries();
    unsupported_v2_flags();
    supported_extension_and_crc();
    full_payload_and_decoders();
    full_payload_log();
  }
  puts("PASS: full 255-byte receive, 24-bit IDs, Common CRC, ODOMETRY/image decode, full logs, signed/unknown framing and heartbeats");
}
