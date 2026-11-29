#ifndef UART_RX_RING_H
#define UART_RX_RING_H

#include <stdint.h>

/* USART2 is 921600 baud, 8N1. The main loop must observe DMA more often
 * than this conservative 10 ms budget (less than a 2048-byte half period).
 * Unsigned differences tolerate one uint32_t rollover, not multiple laps. */
#define UART_RX_DMA_SIZE 4096u
#define UART_RX_DMA_HALF (UART_RX_DMA_SIZE / 2u)
#define UART_TRANSPORT_TICKS_PER_MS 2u
#define UART_RX_GAP_TICKS (10u * UART_TRANSPORT_TICKS_PER_MS)

typedef enum {
  UART_RX_READY,
  UART_RX_RETRY,
  UART_RX_GAP
} UartRxResult;

typedef struct {
  uint32_t halves;
  uint32_t sequence_fault;
} UartRxProgress;

typedef struct {
  uint32_t producer;
  uint32_t ticks;
  uint32_t hal_ms;
} UartRxSnapshot;

typedef struct {
  uint32_t tail;
  uint32_t observed_ticks;
} UartRxCursor;

/* Called only in the DMA IRQ: HT=0, TC=1. Both flags are processed HT then
 * TC by this project's HAL, so a delayed/reordered event cannot go unnoticed.
 * Lost complete IRQ laps are additionally rejected by the independent timer. */
static inline void uart_rx_progress_event(volatile UartRxProgress *progress,
                                         uint32_t phase)
{
  if ((progress->halves & 1u) != phase)
    progress->sequence_fault = 1u;
  ++progress->halves;
}

/* IRQs must be masked while capturing halves, flags-before, NDTR and
 * flags-after. DMA itself keeps running. Pending/new boundary flags or the
 * NDTR=0 reload instant mean retry AFTER restoring IRQs; never guess a lap. */
static inline UartRxResult uart_rx_snapshot_position(
    uint32_t halves, uint32_t sequence_fault, uint32_t remaining,
    uint32_t flags_before, uint32_t flags_after, uint32_t *producer)
{
  uint32_t position;
  if (sequence_fault || remaining > UART_RX_DMA_SIZE) return UART_RX_GAP;
  if (flags_before || flags_after || remaining == 0u) return UART_RX_RETRY;
  position = UART_RX_DMA_SIZE - remaining;
  if ((position / UART_RX_DMA_HALF) != (halves & 1u))
    return UART_RX_RETRY;
  *producer = halves * UART_RX_DMA_HALF + position % UART_RX_DMA_HALF;
  return UART_RX_READY;
}

static inline void uart_rx_cursor_reset(UartRxCursor *cursor, uint32_t ticks)
{
  cursor->tail = 0u;
  cursor->observed_ticks = ticks;
}

/* An exact full ring is dropped too: DMA may already be overwriting its
 * oldest byte. Copies are checked again before any byte reaches the parser. */
static inline UartRxResult uart_rx_pending(const UartRxCursor *cursor,
                                         const UartRxSnapshot *snapshot,
                                         uint32_t *count)
{
  *count = snapshot->producer - cursor->tail;
  if ((uint32_t)(snapshot->ticks - cursor->observed_ticks) >= UART_RX_GAP_TICKS ||
      *count >= UART_RX_DMA_SIZE)
    return UART_RX_GAP;
  return UART_RX_READY;
}

/* This is NOT a hardware byte timestamp. Bytes newly seen in a snapshot
 * arrived after the preceding producer observation. Map that lower bound
 * onto the current HAL clock, subtracting independent elapsed time plus a
 * millisecond rounding margin. HAL ticks lost during IRQ masking therefore
 * cannot turn buffered bytes into fresh samples. Zero is the app's sentinel. */
static inline UartRxResult uart_rx_sample_lower_bound(
    const UartRxCursor *cursor, const UartRxSnapshot *after_copy,
    uint32_t *sample_ms)
{
  uint32_t count;
  uint32_t elapsed = after_copy->ticks - cursor->observed_ticks;
  if (uart_rx_pending(cursor, after_copy, &count) != UART_RX_READY)
    return UART_RX_GAP;
  *sample_ms = after_copy->hal_ms -
      ((elapsed + UART_TRANSPORT_TICKS_PER_MS - 1u) /
       UART_TRANSPORT_TICKS_PER_MS + 1u);
  return *sample_ms == 0u ? UART_RX_GAP : UART_RX_READY;
}

/* Commit the FIRST snapshot, not the post-copy validation: bytes that arrived
 * during the copy belong to the next batch and predate the second snapshot.
 * Empty observations also commit, giving the next batch a valid lower bound. */
static inline void uart_rx_commit(UartRxCursor *cursor,
                                 const UartRxSnapshot *snapshot)
{
  cursor->tail = snapshot->producer;
  cursor->observed_ticks = snapshot->ticks;
}

#endif
