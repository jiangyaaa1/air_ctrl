/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sdmmc.c
  * @brief   This file provides code for the configuration
  *          of the SDMMC instances.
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
#include "sdmmc.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

SD_HandleTypeDef hsd2;

/* SDMMC2 init function */

void MX_SDMMC2_SD_Init(void)
{

  /* USER CODE BEGIN SDMMC2_Init 0 */

  /* USER CODE END SDMMC2_Init 0 */

  /* USER CODE BEGIN SDMMC2_Init 1 */

  /* USER CODE END SDMMC2_Init 1 */
  hsd2.Instance = SDMMC2;
  hsd2.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd2.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd2.Init.BusWide = SDMMC_BUS_WIDE_4B;
  hsd2.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
  hsd2.Init.ClockDiv = 0;
  /* USER CODE BEGIN SDMMC2_Init 2 */

  /* USER CODE END SDMMC2_Init 2 */

}

void HAL_SD_MspInit(SD_HandleTypeDef* sdHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(sdHandle->Instance==SDMMC2)
  {
  /* USER CODE BEGIN SDMMC2_MspInit 0 */

  /* USER CODE END SDMMC2_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SDMMC;
    PeriphClkInitStruct.SdmmcClockSelection = RCC_SDMMCCLKSOURCE_PLL;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* SDMMC2 clock enable */
    __HAL_RCC_SDMMC2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**SDMMC2 GPIO Configuration
    PA0     ------> SDMMC2_CMD
    PB14     ------> SDMMC2_D0
    PB15     ------> SDMMC2_D1
    PD6     ------> SDMMC2_CK
    PB3 (JTDO/TRACESWO)     ------> SDMMC2_D2
    PB4 (NJTRST)     ------> SDMMC2_D3
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_SDIO2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_SDIO2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF11_SDIO2;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN SDMMC2_MspInit 1 */

  /* USER CODE END SDMMC2_MspInit 1 */
  }
}

void HAL_SD_MspDeInit(SD_HandleTypeDef* sdHandle)
{

  if(sdHandle->Instance==SDMMC2)
  {
  /* USER CODE BEGIN SDMMC2_MspDeInit 0 */

  /* USER CODE END SDMMC2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_SDMMC2_CLK_DISABLE();

    /**SDMMC2 GPIO Configuration
    PA0     ------> SDMMC2_CMD
    PB14     ------> SDMMC2_D0
    PB15     ------> SDMMC2_D1
    PD6     ------> SDMMC2_CK
    PB3 (JTDO/TRACESWO)     ------> SDMMC2_D2
    PB4 (NJTRST)     ------> SDMMC2_D3
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4);

    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_6);

  /* USER CODE BEGIN SDMMC2_MspDeInit 1 */

  /* USER CODE END SDMMC2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
volatile uint32_t g_sd_init_detail[5]; /* stage, error, CMD, RESPCMD, RESP1 */

static void sd_init_detail(uint32_t stage)
{
  g_sd_init_detail[1] = hsd2.ErrorCode;
  g_sd_init_detail[2] = hsd2.Instance->CMD & SDMMC_CMD_CMDINDEX;
  g_sd_init_detail[3] = SDMMC_GetCommandResponse(hsd2.Instance);
  g_sd_init_detail[4] = SDMMC_GetResponse(hsd2.Instance, SDMMC_RESP1);
  g_sd_init_detail[0] = stage;
}

static HAL_StatusTypeDef sd_try_init(uint32_t bus_width, uint32_t clock_div)
{
  if (hsd2.State != HAL_SD_STATE_RESET)
  {
    HAL_SD_DeInit(&hsd2);
  }
  __HAL_RCC_SDMMC2_FORCE_RESET();
  __HAL_RCC_SDMMC2_RELEASE_RESET();

  /* Leave the peripheral powered off briefly before a fresh identification. */
  HAL_Delay(10U);
  MX_SDMMC2_SD_Init();
  hsd2.Init.BusWide = bus_width;
  hsd2.Init.ClockDiv = clock_div;
  hsd2.SdCard = (HAL_SD_CardInfoTypeDef){0};
  hsd2.ErrorCode = HAL_SD_ERROR_NONE;
  hsd2.Context = SD_CONTEXT_NONE;

  HAL_StatusTypeDef result = HAL_SD_Init(&hsd2);
  sd_init_detail(bus_width == SDMMC_BUS_WIDE_4B ? 4u : 5u);
  return result;
}

HAL_StatusTypeDef Board_SDMMC2_Init(void)
{
  /* MSP selects PLL1Q. Do not let the HAL keep CLKDIV=0 for UHS cards. */
  const uint32_t target_hz = 10000000U;
  PLL1_ClocksTypeDef clocks = {0};
  HAL_RCCEx_GetPLL1ClockFreq(&clocks);
  const uint32_t divider = (clocks.PLL1_Q_Frequency + 2U * target_hz - 1U) / (2U * target_hz);
  if (divider == 0U || divider > (SDMMC_CLKCR_CLKDIV >> SDMMC_CLKCR_CLKDIV_Pos))
  {
    hsd2.ErrorCode = HAL_SD_ERROR_PARAM;
    return HAL_ERROR;
  }
  HAL_StatusTypeDef result = sd_try_init(SDMMC_BUS_WIDE_4B, divider);
  if (result == HAL_OK)
  {
    return HAL_OK;
  }

  /* A failed ACMD6 can leave the host and card in different bus modes.
     Restart identification before switching to the single data line. */
  return sd_try_init(SDMMC_BUS_WIDE_1B, divider);
}

/* USER CODE END 1 */

