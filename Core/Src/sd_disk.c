#include "sdmmc.h"
#include "FreeRTOS.h"
#include "task.h"
#include "diskio.h"
#include <string.h>

#define SD_TIMEOUT_MS 250u
static DSTATUS status = STA_NOINIT;
/* AXI SRAM is reachable by SDMMC2 IDMA. The board leaves the cache off. */
static uint8_t sector_buffer[512] __attribute__((section(".sd_dma"), aligned(32)));

DSTATUS disk_status(BYTE drive)
{
  return drive == 0 ? status : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE drive)
{
  if (drive == 0 && status && Board_SDMMC2_Init() == HAL_OK) status = 0;
  return disk_status(drive);
}

static int card_ready(void)
{
  uint32_t start = HAL_GetTick();
  do {
    HAL_SD_CardStateTypeDef state = HAL_SD_GetCardState(&hsd2);
    if (state == HAL_SD_CARD_TRANSFER) return 1;
    if (state == HAL_SD_CARD_ERROR) break;
    vTaskDelay(1);
  } while (HAL_GetTick() - start < SD_TIMEOUT_MS);
  status = STA_NOINIT;
  return 0;
}

static DRESULT transfer(DWORD sector, BYTE *read, const BYTE *write)
{
  if (!card_ready()) return RES_ERROR;
  if (write) memcpy(sector_buffer, write, sizeof(sector_buffer));
  __DMB();
  HAL_StatusTypeDef started = write
      ? HAL_SD_WriteBlocks_DMA(&hsd2, sector_buffer, sector, 1)
      : HAL_SD_ReadBlocks_DMA(&hsd2, sector_buffer, sector, 1);
  uint32_t start = HAL_GetTick();
  if (started == HAL_OK) {
    while (hsd2.State == HAL_SD_STATE_BUSY && HAL_GetTick() - start < SD_TIMEOUT_MS) {
      /* Service IDMA completion in task context. The HAL error handler can
       * issue a blocking card command, so do not run it in an MCU IRQ. */
      if (hsd2.Instance->STA & hsd2.Instance->MASK) HAL_SD_IRQHandler(&hsd2);
      if (hsd2.State == HAL_SD_STATE_BUSY) vTaskDelay(1);
    }
    if (hsd2.State == HAL_SD_STATE_READY && hsd2.ErrorCode == HAL_SD_ERROR_NONE &&
        (!write || card_ready())) {
      __DMB();
      if (read) memcpy(read, sector_buffer, sizeof(sector_buffer));
      return RES_OK;
    }
  }
  HAL_SD_Abort(&hsd2);
  HAL_SD_DeInit(&hsd2);
  status = STA_NOINIT;
  return RES_ERROR;
}

DRESULT disk_read(BYTE drive, BYTE *data, DWORD sector, UINT count)
{
  if (drive || !count) return RES_PARERR;
  if (status) return RES_NOTRDY;
  while (count--) {
    DRESULT result = transfer(sector++, data, NULL);
    if (result != RES_OK) return result;
    data += sizeof(sector_buffer);
  }
  return RES_OK;
}

DRESULT disk_write(BYTE drive, const BYTE *data, DWORD sector, UINT count)
{
  if (drive || !count) return RES_PARERR;
  if (status) return RES_NOTRDY;
  while (count--) {
    DRESULT result = transfer(sector++, NULL, data);
    if (result != RES_OK) return result;
    data += sizeof(sector_buffer);
  }
  return RES_OK;
}

DRESULT disk_ioctl(BYTE drive, BYTE command, void *data)
{
  if (drive) return RES_PARERR;
  if (status) return RES_NOTRDY;
  switch (command) {
    case CTRL_SYNC: return card_ready() ? RES_OK : RES_ERROR;
    case GET_SECTOR_COUNT: *(DWORD *)data = hsd2.SdCard.LogBlockNbr; return RES_OK;
    case GET_SECTOR_SIZE: *(WORD *)data = 512; return RES_OK;
    case GET_BLOCK_SIZE: *(DWORD *)data = 1; return RES_OK;
    default: return RES_PARERR;
  }
}
