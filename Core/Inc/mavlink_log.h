#ifndef MAVLINK_LOG_H
#define MAVLINK_LOG_H

#include "mavlink_min.h"
#include <stdint.h>

#define MAVLOG_MAGIC 0x31474C4Du
#define MAVLOG_RECORD_MAGIC 0x3152564Du
#define MAVLOG_ABI 1u
#define MAVLOG_CAPACITY 65536u
#define MAVLOG_RAW 1u
#define MAVLOG_PARSED 2u
#define MAVLOG_RX_GAP 3u
/* Nine-byte prefix: version, seq, sysid, compid, msgid[3], len, wire_len. */
#define MAVLOG_PARSED_EXT 4u

/* Single main-loop producer; SWD is a read-only, independent consumer.
   reserved is published BEFORE touching ring bytes, committed AFTER them.
   Readers must check reserved again after copying to detect overwrite. */
typedef struct {
  uint32_t magic, abi, capacity, build_id;
  uint32_t reserved, committed, rx_bytes, parsed_frames, rx_gaps;
  uint32_t now_ms, exhausted;
} MavLogState;

extern volatile MavLogState g_mavlog_state;
extern volatile uint8_t g_mavlog_buffer[MAVLOG_CAPACITY];

void mavlog_init(uint32_t build_id);
void mavlog_byte(uint8_t byte, uint32_t now_ms);
void mavlog_parsed(const MavMessage *message, const MavParser *parser,
                   uint32_t frame_ms);
void mavlog_gap(uint32_t now_ms);
void mavlog_flush(void);

#endif
