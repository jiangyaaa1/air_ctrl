/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "flight_app.h"
#include "board_log.h"
#include "uart_rx_ring.h"
#include "vision_uart_rx.h"
#include "mavlink_flash_hal.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint8_t data[80];
  uint16_t length;
  uint32_t queued_ticks;
} UartTxFrame;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_TX_QUEUE_SIZE 8u
#define UART_TX_MAX_AGE_TICKS (10u * UART_TRANSPORT_TICKS_PER_MS)
#define UART_RX_ERROR_GAP 0x40000000u
#define UART_TX_ERROR_FAILED 0x80000000u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static FlightApp flight;
static volatile uint8_t rx_dma[UART_RX_DMA_SIZE] __attribute__((section(".uart_dma")));
static uint8_t rx_copy[UART_RX_DMA_SIZE];
static volatile UartRxProgress rx_progress;
static UartRxCursor rx_cursor;
static uint32_t last_telemetry_ms;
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
volatile uint32_t g_uart_loop_max_ticks;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static void flight_loop(void *argument);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* TIM5 is reserved as a free-running 2 kHz transport clock. It keeps
 * running with IRQs masked and while the debugger halts the core.
 * uint32_t subtraction handles rollover; pauses of >=24.85 days are outside
 * this guard's single-rollover assumption. HAL tick remains the app clock. */
static void uart_clock_init(void)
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

static uint32_t uart_clock_ticks(void)
{
  return TIM5->CNT;
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_rx_progress_event(&rx_progress, 0u);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_rx_progress_event(&rx_progress, 1u);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart8 && uart_tx_active) uart_tx_done = 1u;
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_tx_abort_pending = 0u;
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) uart_rx_abort_pending = 0u;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart8) { vision_uart_rx_error(huart); return; }
  uart_rx_error_code |= huart->ErrorCode | UART_RX_ERROR_GAP;
  /* No parsing, flight decisions or blocking aborts inside an IRQ. */
  uart_rx_restart_requested = 1u;
  if (uart_tx_active) uart_tx_fault_requested = 1u;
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
static void uart_send(const uint8_t *data, uint16_t len)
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
  frame->queued_ticks = uart_clock_ticks();
  uart_tx_head = (uint8_t)((uart_tx_head + 1u) % UART_TX_QUEUE_SIZE);
  ++uart_tx_count;
}

static void uart_tx_service(void)
{
  uint32_t ticks = uart_clock_ticks();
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
  snapshot->ticks = uart_clock_ticks();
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
  uart_rx_cursor_reset(&rx_cursor, uart_clock_ticks());
  uart_rx_restart_requested = 0u;
  result = HAL_UART_Receive_DMA(&huart8, (uint8_t *)rx_dma, sizeof(rx_dma));
  if (result != HAL_OK) uart_rx_restart_requested = 1u;
  __set_PRIMASK(primask);
  return result;
}

static void uart_rx_recover(void)
{
  uint32_t ticks = uart_clock_ticks();
  if (!uart_rx_restart_requested) return;
  if (!uart_rx_gap_reported) {
    uart_rx_gap_reported = 1u;
    ++g_uart_rx_gap_count;
    flight_receive_gap(&flight, HAL_GetTick());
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
  if ((uint32_t)(uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS) {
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
        (uint32_t)(uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS) {
      uart_request_gap(UART_RX_ERROR_GAP);
      return;
    }
    flight_receive(&flight, rx_copy[i], sample_ms);
  }
  /* Do not date bytes arriving during the copy with its later validation. */
  uart_rx_commit(&rx_cursor, &before);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_UART8_Init();
  /* USER CODE BEGIN 2 */
  vision_uart_rx_init();
  uart_clock_init();
  flight_init(&flight);
  mavflash_hardware_init();
  if (uart_rx_start() != HAL_OK)
    uart_rx_error_code |= huart8.ErrorCode | UART_RX_ERROR_GAP;
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  board_log_start(flight_loop);
  Error_Handler();
}

static void flight_loop(void *argument)
{
  (void)argument;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t loop_started_ticks = uart_clock_ticks();
    vision_uart_rx_service();
    if (uart_tx_fault_requested) {
      uart_tx_fault_requested = 0u;
      uart_request_gap(UART_RX_ERROR_GAP);
    }
    uart_rx_service();
    if (!uart_rx_restart_requested &&
        (uint32_t)(uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS)
      uart_request_gap(UART_RX_ERROR_GAP);
    if (uart_rx_restart_requested) uart_rx_recover();
    if (flight.terminal && !uart_previous_terminal) uart_tx_flush();
    uart_previous_terminal = flight.terminal;
    /* Reading/parsing can take time. Never schedule with the drain's old tick. */
    /* Do not count commands as sent while the DMA abort still owns TX. */
    if (!uart_rx_restart_requested && !uart_tx_abort_pending)
      flight_tick(&flight, HAL_GetTick(), uart_send);
    if (flight.terminal && !uart_previous_terminal) uart_tx_flush();
    uart_previous_terminal = flight.terminal;
    if (!uart_rx_restart_requested &&
        (uint32_t)(uart_clock_ticks() - rx_cursor.observed_ticks) >= UART_RX_GAP_TICKS)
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
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_telemetry_ms) >= 100u) {
      last_telemetry_ms = now;
      flight_publish_telemetry(&flight, now, uart_rx_error_code | uart_tx_error_code | huart8.ErrorCode);
    }
    if (mavflash_hardware_poll(&flight, HAL_GetTick())) {
      uart_request_gap(UART_RX_ERROR_GAP);
      uart_rx_recover();
    }
    uint32_t loop_ticks = uart_clock_ticks() - loop_started_ticks;
    if (loop_ticks > g_uart_loop_max_ticks) g_uart_loop_max_ticks = loop_ticks;
  }
    /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
