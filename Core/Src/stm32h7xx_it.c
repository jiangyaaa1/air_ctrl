/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32h7xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "board_log.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
typedef struct {
  uint32_t exception, exc_return, msp, psp;
  uint32_t cfsr, hfsr, mmfar, bfar, vtor;
} BoardFault;

volatile BoardFault g_board_fault;

/* Leave the fault evidence readable over SWD, even without a debugger. */
__attribute__((used, noinline, noreturn))
static void board_fault_capture(uint32_t exc_return, uint32_t msp, uint32_t psp)
{
  __disable_irq();
  g_board_fault.exc_return = exc_return;
  g_board_fault.msp = msp;
  g_board_fault.psp = psp;
  g_board_fault.cfsr = SCB->CFSR;
  g_board_fault.hfsr = SCB->HFSR;
  g_board_fault.mmfar = SCB->MMFAR;
  g_board_fault.bfar = SCB->BFAR;
  g_board_fault.vtor = SCB->VTOR;
  __DMB();
  g_board_fault.exception = __get_IPSR();
  while (1) {}
}

#define CAPTURE_BOARD_FAULT() __asm volatile( \
    "mov r0, lr\n" \
    "mrs r1, msp\n" \
    "mrs r2, psp\n" \
    "b board_fault_capture\n")


/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/

extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_uart8_rx;
extern DMA_HandleTypeDef hdma_uart8_tx;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart8;

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
__attribute__((naked))
void HardFault_Handler(void)
{
  CAPTURE_BOARD_FAULT();
}

/**
  * @brief This function handles Memory management fault.
  */
__attribute__((naked))
void MemManage_Handler(void)
{
  CAPTURE_BOARD_FAULT();
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
__attribute__((naked))
void BusFault_Handler(void)
{
  CAPTURE_BOARD_FAULT();
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
__attribute__((naked))
void UsageFault_Handler(void)
{
  CAPTURE_BOARD_FAULT();
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */
  board_log_tick();

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

void DMA1_Stream0_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

void DMA1_Stream5_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_uart8_rx);
}

void DMA1_Stream6_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_uart8_tx);
}

void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

void UART8_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart8);
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
