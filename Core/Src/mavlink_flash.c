#include "mavlink_flash.h"
#include "mavlink_log.h"
#include "mavlink_min.h"
#include <string.h>

volatile MavFlashState g_mavflash_state;
volatile uint32_t g_mavflash_request;
_Static_assert(sizeof(MavFlashState) == 56u, "Flash log ABI changed");
static MavFlashIO backend;
static uint32_t current_build;
static uint8_t staged[276];
static uint32_t staged_size, staged_word, staged_payload, staged_cursor;
static uint32_t stop_target;

uint32_t mavflash_crc32(const uint8_t *data, uint32_t length)
{
  uint32_t crc = 0xFFFFFFFFu;
  for (uint32_t i=0; i<length; ++i) {
    crc ^= data[i];
    for (unsigned b=0; b<8; ++b)
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

static void read_bytes(uint32_t offset, uint8_t *out, uint32_t length)
{
  for (uint32_t i=0; i<length; i+=4) mav_put_u32(out+i, backend.read(offset+i));
}

void mavflash_init(const MavFlashIO *io, uint32_t build_id)
{
  MavFlashState state = {0};
  backend = *io;
  current_build = build_id;
  staged_size = staged_word = 0;
  stop_target = UINT32_MAX;
  g_mavflash_request = 0;
  state.magic = MAVFLASH_MAGIC; state.abi = MAVFLASH_ABI;
  state.phase = MF_INVALID;
  if (backend.read(0) == UINT32_MAX) {
    int empty=1;
    for (uint32_t i=0; i<MAVFLASH_SIZE; i+=4)
      if (backend.read(i) != UINT32_MAX) { empty=0; break; }
    if (empty) state.phase=MF_EMPTY;
    g_mavflash_state=state;
    return;
  }
  uint8_t header[40];
  read_bytes(0,header,sizeof(header));
  if (mav_get_u32(header)!=MAVFLASH_MAGIC || mav_get_u32(header+4)!=MAVFLASH_ABI ||
      mav_get_u32(header+8)!=40u || mav_get_u32(header+12)!=MAVFLASH_SIZE ||
      mav_get_u32(header+32)!=mavflash_crc32(header,32) ||
      mav_get_u32(header+36)!=MAVFLASH_COMMIT) {
    g_mavflash_state=state;
    return;
  }
  state.phase=MF_STOPPED;
  state.log_build_id=mav_get_u32(header+16);
  state.start_ms=mav_get_u32(header+20);
  state.source_cursor=mav_get_u32(header+24);
  state.write_offset=40u;
  while (state.write_offset + 20u <= MAVFLASH_SIZE) {
    uint32_t p=state.write_offset;
    if (backend.read(p)==UINT32_MAX) break;
    uint32_t length=backend.read(p+4), cursor=backend.read(p+8);
    if (backend.read(p)!=MAVFLASH_BLOCK_MAGIC || length>256u || length%4u ||
        p+20u+length>MAVFLASH_SIZE || backend.read(p+16u+length)!=MAVFLASH_COMMIT) {
      state.tail_incomplete=1u; break;
    }
    read_bytes(p+16u,staged,length);
    if (mavflash_crc32(staged,length)!=backend.read(p+12u)) {
      state.tail_incomplete=1u; break;
    }
    if (cursor<state.source_cursor) { state.tail_incomplete=1u; break; }
    state.lost_bytes += cursor-state.source_cursor;
    state.source_cursor=cursor+length;
    state.record_bytes+=length;
    state.write_offset+=20u+length;
    ++state.blocks;
    if (!length) break; /* Explicit clean end-of-log block. */
  }
  if (state.write_offset+24u>MAVFLASH_SIZE) state.phase=MF_FULL;
  g_mavflash_state=state;
}

int mavflash_command(uint32_t request, int erase_allowed, uint32_t now_ms)
{
  if (!request || request==g_mavflash_state.request_ack) return 0;
  uint32_t command=request & 0xFFu;
  if (command==2u) {
    mavflash_stop();
    g_mavflash_state.command_result=MF_OK;
    g_mavflash_state.request_ack=request;
    return 0;
  }
  if (command!=1u || !erase_allowed) {
    g_mavflash_state.command_result=MF_DENIED;
    g_mavflash_state.request_ack=request;
    return 0;
  }
  if (g_mavflash_state.phase==MF_RECORDING || g_mavflash_state.phase==MF_STOPPING ||
      g_mavflash_state.phase==MF_STARTING) {
    g_mavflash_state.command_result=MF_BUSY;
    g_mavflash_state.request_ack=request;
    return 0;
  }
  g_mavflash_state.phase=MF_ERASING;
  if (!backend.erase()) {
    g_mavflash_state.phase=MF_ERROR;
    g_mavflash_state.command_result=MF_IO_ERROR;
    g_mavflash_state.request_ack=request;
    return 1;
  }
  /* Erasing happened only while disarmed. Start after its discarded RX span. */
  mavlog_flush();
  MavFlashState state={0};
  state.magic=MAVFLASH_MAGIC; state.abi=MAVFLASH_ABI; state.phase=MF_STARTING;
  state.log_build_id=current_build; state.start_ms=now_ms;
  state.source_cursor=g_mavlog_state.committed;
  state.request_ack=request;
  g_mavflash_state=state;
  mav_put_u32(staged,MAVFLASH_MAGIC);
  mav_put_u32(staged+4,MAVFLASH_ABI);
  mav_put_u32(staged+8,40u);
  mav_put_u32(staged+12,MAVFLASH_SIZE);
  mav_put_u32(staged+16,current_build);
  mav_put_u32(staged+20,now_ms);
  mav_put_u32(staged+24,state.source_cursor);
  mav_put_u32(staged+28,0u);
  mav_put_u32(staged+32,mavflash_crc32(staged,32));
  mav_put_u32(staged+36,MAVFLASH_COMMIT);
  staged_size=40u; staged_word=0; staged_payload=0;
  stop_target=UINT32_MAX;
  return 1;
}

void mavflash_stop(void)
{
  if (g_mavflash_state.phase==MF_RECORDING || g_mavflash_state.phase==MF_STARTING) {
    mavlog_flush();
    stop_target=g_mavlog_state.committed;
    /* Starting must finish the durable header before transitioning. */
    if (g_mavflash_state.phase==MF_RECORDING) g_mavflash_state.phase=MF_STOPPING;
  }
}

void mavflash_service(void)
{
  uint32_t phase=g_mavflash_state.phase;
  if (phase!=MF_STARTING && phase!=MF_RECORDING && phase!=MF_STOPPING) return;
  if (!staged_size) {
    uint32_t end=g_mavlog_state.committed;
    uint32_t cursor=g_mavflash_state.source_cursor;
    if (end<cursor) { g_mavflash_state.phase=MF_ERROR; return; }
    if (end-cursor>MAVLOG_CAPACITY) {
      uint32_t next=end-MAVLOG_CAPACITY;
      g_mavflash_state.lost_bytes+=next-cursor;
      cursor=next;
    }
    if (stop_target!=UINT32_MAX && end>stop_target) end=stop_target;
    if (cursor>end) { /* A slow writer lost the entire requested tail. */
      cursor=end;
    }
    uint32_t length=end-cursor;
    if (length>256u) length=256u;
    if (!length && stop_target==UINT32_MAX) return;
    uint32_t remaining=MAVFLASH_SIZE-g_mavflash_state.write_offset;
    if (remaining<20u || (length && remaining<24u)) {
      g_mavflash_state.phase=MF_FULL; return;
    }
    if (length>remaining-20u) length=(remaining-20u)&~3u;
    for (uint32_t i=0; i<length; ++i)
      staged[16u+i]=g_mavlog_buffer[(cursor+i)&(MAVLOG_CAPACITY-1u)];
    mav_put_u32(staged,MAVFLASH_BLOCK_MAGIC);
    mav_put_u32(staged+4,length);
    mav_put_u32(staged+8,cursor);
    mav_put_u32(staged+12,mavflash_crc32(staged+16,length));
    mav_put_u32(staged+16u+length,MAVFLASH_COMMIT);
    staged_size=20u+length; staged_word=0;
    staged_payload=length; staged_cursor=cursor;
  }
  uint32_t offset=g_mavflash_state.write_offset+staged_word;
  uint32_t value=mav_get_u32(staged+staged_word);
  uint32_t before=backend.ticks();
  int okay=backend.program(offset,value);
  uint32_t elapsed=backend.ticks()-before;
  if (elapsed>g_mavflash_state.max_program_ticks) g_mavflash_state.max_program_ticks=elapsed;
  if (!okay || backend.read(offset)!=value || elapsed>=4u) {
    g_mavflash_state.phase=MF_ERROR;
    g_mavflash_state.command_result=elapsed>=4u ? MF_TIMING : MF_IO_ERROR;
    return;
  }
  staged_word+=4u;
  if (staged_word==staged_size) {
    g_mavflash_state.write_offset+=staged_size;
    staged_size=0;
    if (phase==MF_STARTING) {
      g_mavflash_state.phase=stop_target==UINT32_MAX ? MF_RECORDING : MF_STOPPING;
    } else {
      g_mavflash_state.record_bytes+=staged_payload;
      g_mavflash_state.source_cursor=staged_cursor+staged_payload;
      ++g_mavflash_state.blocks;
      if (!staged_payload) g_mavflash_state.phase=MF_STOPPED;
    }
  }
}
