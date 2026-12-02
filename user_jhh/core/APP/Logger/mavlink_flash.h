#ifndef MAVLINK_FLASH_H
#define MAVLINK_FLASH_H

#include <stdint.h>

/* Sectors 5,6,7 of the 512 KiB STM32F407VE. Linkers reserve this entire area. */
#define MAVFLASH_BASE 0x08100000u
/* Bank 2 stores one logical 32-bit word per H743 256-bit flash word. */
#define MAVFLASH_WORD_STRIDE 32u
#define MAVFLASH_SIZE (128u * 1024u)
#define MAVFLASH_MAGIC 0x314C464Du
#define MAVFLASH_BLOCK_MAGIC 0x31424C46u
#define MAVFLASH_COMMIT 0xA55A3CC3u
#define MAVFLASH_ABI 1u
enum { MF_EMPTY=1, MF_RECORDING, MF_STOPPED, MF_FULL, MF_ERROR,
       MF_ERASING, MF_INVALID, MF_STARTING, MF_STOPPING };
enum { MF_OK=0, MF_DENIED=1, MF_IO_ERROR=2, MF_BUSY=3, MF_TIMING=4 };

typedef struct {
  uint32_t magic, abi, phase, write_offset, record_bytes, source_cursor;
  uint32_t lost_bytes, blocks, log_build_id, start_ms;
  uint32_t request_ack, command_result, max_program_ticks, tail_incomplete;
} MavFlashState;
typedef struct {
  uint32_t (*read)(uint32_t offset);
  int (*program)(uint32_t offset, uint32_t value);
  int (*erase)(void);
  uint32_t (*ticks)(void); /* 2 kHz independent timer */
} MavFlashIO;

extern volatile MavFlashState g_mavflash_state;
/* One atomic request word: sequence in bits 31..8, command 1=start/erase,2=stop. */
extern volatile uint32_t g_mavflash_request;
void mavflash_init(const MavFlashIO *io, uint32_t build_id);
/* Returns 1 iff a potentially long erase was attempted; RX must then resync. */
int mavflash_command(uint32_t request, int erase_allowed, uint32_t now_ms);
void mavflash_stop(void);
/* At most ONE Flash word is programmed per call. Never erases here. */
void mavflash_service(void);
uint32_t mavflash_crc32(const uint8_t *data, uint32_t length);

#endif
