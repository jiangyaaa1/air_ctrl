#include "mavlink_flash_hal.h"
#include "mavlink_flash.h"
#include "flight_build_id.h"
#include "stm32h7xx_hal.h"

static uint8_t supported, seen_armed;
static uint32_t flash_address(uint32_t offset)
{
  return MAVFLASH_BASE + (offset / sizeof(uint32_t)) * MAVFLASH_WORD_STRIDE;
}

static uint32_t flash_read(uint32_t offset)
{
  if (offset%4u || offset>MAVFLASH_SIZE-4u) return 0;
  return *(volatile const uint32_t *)flash_address(offset);
}
static int flash_program(uint32_t offset,uint32_t value)
{
  if (offset%4u || offset>MAVFLASH_SIZE-4u || flash_read(offset)!=UINT32_MAX) return 0;
  if (value==UINT32_MAX) return 1;
  /* Each logical word, including the commit marker, is programmed once. */
  const uint32_t flashword[MAVFLASH_WORD_STRIDE / sizeof(uint32_t)] = {
    value, UINT32_MAX, UINT32_MAX, UINT32_MAX,
    UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX
  };
  if (HAL_FLASH_Unlock()!=HAL_OK) return 0;
  HAL_StatusTypeDef result=HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                                             flash_address(offset),
                                             (uint32_t)flashword);
  HAL_FLASH_Lock();
  return result==HAL_OK;
}
static int flash_erase(void)
{
  FLASH_EraseInitTypeDef erase={0};
  uint32_t error=0;
  erase.TypeErase=FLASH_TYPEERASE_SECTORS;
  erase.Banks=FLASH_BANK_2;
  erase.Sector=FLASH_SECTOR_0;
  erase.NbSectors=FLASH_SECTOR_TOTAL;
  erase.VoltageRange=FLASH_VOLTAGE_RANGE_3;
  if (HAL_FLASH_Unlock()!=HAL_OK) return 0;
  HAL_StatusTypeDef result=HAL_FLASHEx_Erase(&erase,&error);
  HAL_FLASH_Lock();
  return result==HAL_OK;
}
static uint32_t flash_ticks(void) { return TIM5->CNT; }
void mavflash_hardware_init(void)
{
  uint16_t kib=*(volatile const uint16_t *)FLASH_SIZE_DATA_REGISTER;
  supported=(kib==2048u && (FLASH->OPTSR_CUR & FLASH_OPTSR_SWAP_BANK_OPT)==0u);
  if (supported) {
    const MavFlashIO io={flash_read,flash_program,flash_erase,flash_ticks};
    mavflash_init(&io,FLIGHT_BUILD_ID);
  }
  seen_armed=0;
}
int mavflash_hardware_poll(const FlightApp *app,uint32_t now)
{
  if (!supported) return 0;
  int disarmed_fresh=app->ever_disarmed && !app->armed && app->heartbeat_ms &&
                     (uint32_t)(now-app->heartbeat_ms)<=1000u;
  int allowed=mavflash_erase_allowed(app,now);
  uint32_t before=g_mavflash_state.phase;
  int erased=mavflash_command(g_mavflash_request,allowed,now);
  if (erased) seen_armed=0;
  if ((before==MF_RECORDING || before==MF_STARTING) && app->armed) seen_armed=1;
  if (seen_armed && disarmed_fresh) { mavflash_stop(); seen_armed=0; }
  mavflash_service();
  return erased;
}
