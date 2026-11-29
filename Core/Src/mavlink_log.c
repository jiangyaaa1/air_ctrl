#include "mavlink_log.h"
#include <string.h>

volatile MavLogState g_mavlog_state;
_Alignas(4) volatile uint8_t g_mavlog_buffer[MAVLOG_CAPACITY];
_Static_assert(sizeof(MavLogState) == 44u, "MAVLink log ABI size changed");
static uint8_t pending[128];
static uint16_t pending_count;
static uint32_t pending_ms;

static void barrier(void) { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

static void record(uint16_t kind, const uint8_t *payload, uint16_t length,
                   uint32_t now_ms)
{
  uint8_t header[16];
  uint32_t start = g_mavlog_state.committed;
  uint32_t size = (16u + length + 3u) & ~3u;
  if (g_mavlog_state.exhausted) return;
  /* Never wrap the absolute byte cursor: old host cursors must stay unique.
     Exhaustion only stops diagnostics, never the flight receive path. */
  if (start > UINT32_MAX - size) {
    g_mavlog_state.exhausted = 1u;
    return;
  }
  mav_put_u32(header, MAVLOG_RECORD_MAGIC);
  mav_put_u16(header + 4, kind);
  mav_put_u16(header + 6, length);
  mav_put_u32(header + 8, now_ms);
  mav_put_u32(header + 12, g_mavlog_state.rx_bytes);
  g_mavlog_state.reserved = start + size;
  barrier();
  for (uint32_t i = 0; i < size; ++i) {
    uint8_t value = i < 16u ? header[i] :
                    i < 16u + length ? payload[i - 16u] : 0u;
    g_mavlog_buffer[(start + i) & (MAVLOG_CAPACITY - 1u)] = value;
  }
  barrier();
  g_mavlog_state.committed = start + size;
}

void mavlog_init(uint32_t build_id)
{
  MavLogState state = {0};
  state.abi = MAVLOG_ABI;
  state.capacity = MAVLOG_CAPACITY;
  state.build_id = build_id;
  pending_count = 0;
  g_mavlog_state = state;
  barrier();
  g_mavlog_state.magic = MAVLOG_MAGIC;
}

void mavlog_flush(void)
{
  if (pending_count) {
    record(MAVLOG_RAW, pending, pending_count, pending_ms);
    pending_count = 0;
  }
}

void mavlog_byte(uint8_t byte, uint32_t now_ms)
{
  if (pending_count && pending_ms != now_ms) mavlog_flush();
  pending_ms = now_ms;
  pending[pending_count++] = byte;
  ++g_mavlog_state.rx_bytes;
  g_mavlog_state.now_ms = now_ms;
  if (pending_count == sizeof(pending)) mavlog_flush();
}

void mavlog_parsed(const MavMessage *message, const MavParser *parser,
                   uint32_t frame_ms)
{
  uint8_t data[9 + sizeof(message->payload)];
  mavlog_flush();
  data[0] = parser->v2;
  data[1] = parser->seq;
  data[2] = message->sysid;
  data[3] = message->compid;
  data[4] = (uint8_t)message->msgid;
  data[5] = (uint8_t)(message->msgid >> 8);
  data[6] = (uint8_t)(message->msgid >> 16);
  data[7] = message->len;
  data[8] = parser->len;
  memcpy(data + 9, message->payload, message->len);
  record(MAVLOG_PARSED_EXT, data, (uint16_t)(9u + message->len), frame_ms);
  ++g_mavlog_state.parsed_frames;
}

void mavlog_gap(uint32_t now_ms)
{
  mavlog_flush();
  record(MAVLOG_RX_GAP, 0, 0, now_ms);
  ++g_mavlog_state.rx_gaps;
  g_mavlog_state.now_ms = now_ms;
}
