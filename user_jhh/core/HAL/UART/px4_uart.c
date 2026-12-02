/* UART8 DMA 收发、队列期限、断流检测与恢复；只在任务上下文解析数据。 */
#include "px4_uart.h"
#include "uart_rx_ring.h"
#include <string.h>

typedef struct {
  uint8_t data[80];
  uint16_t length;
  uint32_t queued_ticks;
} UartTxFrame;
#define UART_TX_QUEUE_SIZE 8u
#define UART_TX_MAX_AGE_TICKS (10u * UART_TRANSPORT_TICKS_PER_MS)
#define UART_RX_ERROR_GAP 0x40000000u
#define UART_TX_ERROR_FAILED 0x80000000u
static FlightApp *flight;
static volatile uint8_t rx_dma[UART_RX_DMA_SIZE] __attribute__((section(".uart_dma")));
static uint8_t rx_copy[UART_RX_DMA_SIZE];
static volatile UartRxProgress rx_progress;
static UartRxCursor rx_cursor;
static uint32_t last_uart_restart_ticks;
static volatile uint8_t uart_rx_restart_requested;
static volatile uint8_t uart_rx_abort_pending;
static uint8_t uart_rx_gap_reported;
static volatile uint32_t uart_rx_error_code;
static uint32_t uart_tx_error_code;
static UartTxFrame uart_tx_queue[UART_TX_QUEUE_SIZE] __attribute__((section(".uart_dma")));
static uint8_t uart_tx_head, uart_tx_tail, uart_tx_count;
static volatile uint8_t uart_tx_active, uart_tx_done, uart_tx_abort_pending;
static volatile uint8_t uart_tx_fault_requested;
static uint32_t uart_tx_started_ticks;
static uint8_t uart_previous_terminal;
/* Debug-only counters; no change to the published telemetry ABI. */
volatile uint32_t g_uart_rx_gap_count;
/* TIM5 is reserved as a free-running 2 kHz transport clock. It keeps
 * running with IRQs masked and while the debugger halts the core.
 * uint32_t subtraction handles rollover; pauses of >=24.85 days are outside
 * this guard's single-rollover assumption. HAL tick remains the app clock. */
void px4_uart_clock_init(void)
{
  /* TIMPRE=0 gives 2 x PCLK1 when the APB1 divider is greater than 1. */
  CLEAR_BIT(RCC->CFGR, RCC_CFGR_TIMPRE);
  uint32_t timer_hz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) != RCC_APB1_DIV1)
    timer_hz *= 2u;
  if (timer_hz % 2000u != 0u || timer_hz / 2000u == 0u ||
      timer_hz / 2000u > 65536u)
    Error_Handler();
  __HAL_RCC_TIM5_CLK_ENABLE();
  __HAL_RCC_TIM5_FORCE_RESET();
  __HAL_RCC_TIM5_RELEASE_RESET();
  DBGMCU->APB1LFZ1 &= ~DBGMCU_APB1LFZ1_DBG_TIM5;
  TIM5->CR1 = 0u;
  TIM5->PSC = timer_hz / 2000u - 1u;
  TIM5->ARR = 0xFFFFFFFFu;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->SR = 0u;
  TIM5->CNT = 0u;
  TIM5->CR1 = TIM_CR1_CEN;
}

uint32_t px4_uart_clock_ticks(void)
{
  return TIM5->CNT;
}

static void uart_tx_flush(void)
{
  uart_tx_count = uart_tx_head = uart_tx_tail = 0u;
  if (!uart_tx_abort_pending &&
      (uart_tx_active || huart8.gState == HAL_UART_STATE_BUSY_TX)) {
    uart_tx_abort_pending = 1u;
    /* The active slot must not be reused until the DMA abort completes. */
    HAL_UART_AbortTransmit_IT(&huart8);
  }
  uart_tx_active = uart_tx_done = 0u;
}

static void uart_request_gap(uint32_t error)
{
  uart_rx_error_code |= error;
  uart_rx_restart_requested = 1u;
}

/* Called by flight_tick in main context. Copy stack-backed MAVLink frames
 * into eight owned slots; DMA/USART completion releases one in main context.
 * Queue overflow or a 10 ms queue/transfer timeout is a transport failure,
 * never an unbounded wait or a silent command replacement. */
void px4_uart_send(const uint8_t *data, uint16_t len)
{
  if (uart_rx_restart_requested || uart_tx_abort_pending) return;
  if (data == NULL || len == 0u || len > sizeof(uart_tx_queue[0].data) ||
      uart_tx_count == UART_TX_QUEUE_SIZE) {
    uart_tx_error_code |= UART_TX_ERROR_FAILED;
    uart_tx_fault_requested = 1u;
    return;
  }
  UartTxFrame *frame = &uart_tx_queue[uart_tx_head];
  memcpy(frame->data, data, len);
  frame->length = len;
  frame->queued_ticks = px4_uart_clock_ticks();
  uart_tx_head = (uint8_t)((uart_tx_head + 1u) % UART_TX_QUEUE_SIZE);
  ++uart_tx_count;
}

static void uart_tx_service(void)
{
  uint32_t ticks = px4_uart_clock_ticks();
  if (uart_tx_abort_pending || uart_rx_restart_requested) return;
  if (uart_tx_active && uart_tx_done) {
    uart_tx_done = uart_tx_active = 0u;
    uart_tx_tail = (uint8_t)((uart_tx_tail + 1u) % UART_TX_QUEUE_SIZE);
    --uart_tx_count;
  }
  if ((uart_tx_active &&
       (uint32_t)(ticks - uart_tx_started_ticks) >= UART_TX_MAX_AGE_TICKS) ||
      (uart_tx_count && (uint32_t)(ticks -
       uart_tx_queue[uart_tx_tail].queued_ticks) >= UART_TX_MAX_AGE_TICKS)) {
    uart_tx_error_code |= UART_TX_ERROR_FAILED;
    uart_tx_fault_requested = 1u;
    return;
  }
  if (!uart_tx_active && uart_tx_count) {
    UartTxFrame *frame = &uart_tx_queue[uart_tx_tail];
    uart_tx_started_ticks = ticks;
    uart_tx_done = 0u;
    uart_tx_active = 1u;
    __DMB();
    if (HAL_UART_Transmit_DMA(&huart8, frame->data, frame->length) != HAL_OK) {
      uart_tx_active = 0u;
      uart_tx_error_code |= huart8.ErrorCode | UART_TX_ERROR_FAILED;
      uart_tx_fault_requested = 1u;
    }
  }
}

/* Brief CPU IRQ exclusion does not stop DMA. Read both boundary flags around
 * NDTR and reject a pending/crossing half boundary, including NDTR reload=0.
 * The IRQ runs after PRIMASK restoration and supplies the absolute half count.
 * A stalled/missing IRQ cannot be trusted indefinitely: TIM5 limits retries. */
static UartRxResult uart_rx_snapshot(UartRxSnapshot *snapshot)
{
  uint32_t primask = __get_PRIMASK();
  uint32_t boundary_flags, error_flags, before, after, remaining, halves, fault;
  UartRxResult result;
  __disable_irq();
  boundary_flags = __HAL_DMA_GET_HT_FLAG_INDEX(huart8.hdmarx) |
                   __HAL_DMA_GET_TC_FLAG_INDEX(huart8.hdmarx);
  error_flags = __HAL_DMA_GET_TE_FLAG_INDEX(huart8.hdmarx) |
                __HAL_DMA_GET_DME_FLAG_INDEX(huart8.hdmarx) |
                __HAL_DMA_GET_FE_FLAG_INDEX(huart8.hdmarx);
  halves = rx_progress.halves;
  fault = rx_progress.sequence_fault;
  before = __HAL_DMA_GET_FLAG(huart8.hdmarx, boundary_flags | error_flags);
  snapshot->hal_ms = HAL_GetTick();
  snapshot->ticks = px4_uart_clock_ticks();
  remaining = __HAL_DMA_GET_COUNTER(huart8.hdmarx);
  after = __HAL_DMA_GET_FLAG(huart8.hdmarx, boundary_flags | error_flags);
  if ((before | after) & error_flags) fault = 1u;
  result = uart_rx_snapshot_position(halves, fault, remaining, before, after,
                                     &snapshot->producer);
  __DMB();
  __set_PRIMASK(primask);
  return result;
}

static HAL_StatusTypeDef uart_rx_start(void)
{
  uint32_t primask = __get_PRIMASK();
  HAL_StatusTypeDef result;
  __disable_irq();
  rx_progress.halves = rx_progress.sequence_fault = 0u;
  uart_rx_cursor_reset(&rx_cursor, px4_uart_clock_ticks());
  uart_rx_restart_requested = 0u;
  result = HAL_UART_Receive_DMA(&huart8, (uint8_t *)rx_dma, sizeof(rx_dma));
  if (result != HAL_OK) uart_rx_restart_requested = 1u;
  __set_PRIMASK(primask);
  return result;
}

static void uart_rx_recover(void)
{
  uint32_t ticks = px4_uart_clock_ticks();
  if (!uart_rx_restart_requested) return;
  if (!uart_rx_gap_reported) {
    uart_rx_gap_reported = 1u;
    ++g_uart_rx_gap_count;
    flight_receive_gap(flight, HAL_GetTick());
    uart_tx_flush();
  }
  /* ABORT is already waiting for its DMA completion IRQ. READY with a stale
   * UART BUSY_RX state instead needs the HAL's immediate abort completion. */
  if (!uart_rx_abort_pending && huart8.RxState != HAL_UART_STATE_READY &&
      huart8.hdmarx->State != HAL_DMA_STATE_ABORT) {
    uart_rx_abort_pending = 1u;
    HAL_UART_AbortReceive_IT(&huart8);
  }
  if (!uart_rx_abort_pending && huart8.RxState == HAL_UART_STATE_READY &&
      (uint32_t)(ticks - last_uart_restart_ticks) >=
      20u * UART_TRANSPORT_TICKS_PER_MS) {
    last_uart_restart_ticks = ticks;
    if (uart_rx_start() == HAL_OK) uart_rx_gap_reported = 0u;
  }
}

static void uart_rx_service(void)
{
  UartRxSnapshot before, after;
  uint32_t count, check_count, sample_ms;
  UartRxResult result;
  if (uart_rx_restart_requested) { uart_rx_recover(); return; }
  if ((uint32_t)(px4_uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS) {
    uart_request_gap(UART_RX_ERROR_GAP);
    return;
  }
  result = uart_rx_snapshot(&before);
  if (result == UART_RX_RETRY) return;
  if (result == UART_RX_GAP ||
      uart_rx_pending(&rx_cursor, &before, &count) != UART_RX_READY) {
    uart_request_gap(UART_RX_ERROR_GAP);
    return;
  }
  if (count == 0u) { uart_rx_commit(&rx_cursor, &before); return; }
  for (uint32_t i = 0u; i < count; ++i)
    rx_copy[i] = rx_dma[(rx_cursor.tail + i) & (UART_RX_DMA_SIZE - 1u)];
  __DMB();
  result = uart_rx_snapshot(&after);
  if (result == UART_RX_RETRY) return;
  if (result == UART_RX_GAP ||
      uart_rx_pending(&rx_cursor, &after, &check_count) != UART_RX_READY ||
      uart_rx_sample_lower_bound(&rx_cursor, &after, &sample_ms) != UART_RX_READY) {
    uart_request_gap(UART_RX_ERROR_GAP);
    return;
  }
  for (uint32_t i = 0u; i < count; ++i) {
    if (uart_rx_restart_requested || rx_progress.sequence_fault ||
        (uint32_t)(px4_uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS) {
      uart_request_gap(UART_RX_ERROR_GAP);
      return;
    }
    flight_receive(flight, rx_copy[i], sample_ms);
  }
  /* Do not date bytes arriving during the copy with its later validation. */
  uart_rx_commit(&rx_cursor, &before);
}

void px4_uart_rx_half_complete(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_rx_progress_event(&rx_progress, 0u);
}

void px4_uart_rx_complete(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_rx_progress_event(&rx_progress, 1u);
}

void px4_uart_tx_complete(UART_HandleTypeDef *huart)
{
  if (huart == &huart8 && uart_tx_active) uart_tx_done = 1u;
}

void px4_uart_tx_abort_complete(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_tx_abort_pending = 0u;
}

void px4_uart_rx_abort_complete(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_rx_abort_pending = 0u;
}

void px4_uart_error(UART_HandleTypeDef *huart)
{
  if (huart != &huart8) return;
  uart_rx_error_code |= huart->ErrorCode | UART_RX_ERROR_GAP;
  /* No parsing, flight decisions or blocking aborts inside an IRQ. */
  uart_rx_restart_requested = 1u;
  if (uart_tx_active) uart_tx_fault_requested = 1u;
}


void px4_uart_before_tick(void)
{
    if (uart_tx_fault_requested) {
      uart_tx_fault_requested = 0u;
      uart_request_gap(UART_RX_ERROR_GAP);
    }
    uart_rx_service();
    if (!uart_rx_restart_requested &&
        (uint32_t)(px4_uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS)
      uart_request_gap(UART_RX_ERROR_GAP);
    if (uart_rx_restart_requested) uart_rx_recover();
    if (flight->terminal && !uart_previous_terminal) uart_tx_flush();
    uart_previous_terminal = flight->terminal;
}

void px4_uart_after_tick(void)
{
    if (flight->terminal && !uart_previous_terminal) uart_tx_flush();
    uart_previous_terminal = flight->terminal;
    if (!uart_rx_restart_requested &&
        (uint32_t)(px4_uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS)
      uart_request_gap(UART_RX_ERROR_GAP);
    if (uart_tx_fault_requested) {
      uart_tx_fault_requested = 0u;
      uart_request_gap(UART_RX_ERROR_GAP);
    }
    if (uart_rx_restart_requested) uart_rx_recover();
    else uart_tx_service();
    if (uart_tx_fault_requested) {
      uart_tx_fault_requested = 0u;
      uart_request_gap(UART_RX_ERROR_GAP);
      uart_rx_recover();
    }
}

void px4_uart_init(FlightApp *app)
{
  flight = app;
  if (uart_rx_start() != HAL_OK)
    uart_rx_error_code |= huart8.ErrorCode | UART_RX_ERROR_GAP;
}

int px4_uart_can_tick(void)
{
  return !uart_rx_restart_requested && !uart_tx_abort_pending;
}

void px4_uart_invalidate(void)
{
  uart_request_gap(UART_RX_ERROR_GAP);
  uart_rx_recover();
}

uint32_t px4_uart_error_code(void)
{
  return uart_rx_error_code | uart_tx_error_code | huart8.ErrorCode;
}
