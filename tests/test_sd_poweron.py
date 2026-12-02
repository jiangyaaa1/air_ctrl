"""Run the production HAL power-on state machine against a simulated SD card.

The real function is extracted verbatim because the full HAL needs ARM MMIO.
These tests verify the wire argument, ready/busy handling and timeout without
pretending to test the physical card, SDMMC electrical interface or FatFs.
"""
from pathlib import Path
import subprocess
import tempfile
import threading
import unittest
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from web import sd_logs


PRELUDE = r'''
#include <stdint.h>
#include <stdio.h>
#include <limits.h>
#define __IO volatile
#define USE_SD_TRANSCEIVER 0
#define HAL_SD_ERROR_NONE 0U
#define HAL_SD_ERROR_UNSUPPORTED_FEATURE 0x02000000U
#define HAL_SD_ERROR_INVALID_VOLTRANGE 0x01000000U
#define SDMMC_ERROR_CMD_RSP_TIMEOUT 2U
#define CARD_V1_X 0U
#define CARD_V2_X 1U
#define CARD_SDSC 0U
#define CARD_SDHC_SDXC 1U
#define SDMMC_RESP1 0U
#define SDMMC_SWDATATIMEOUT 2000U
#define SDMMC_MAX_VOLT_TRIAL 0xFFFFU
#define SDMMC_HIGH_CAPACITY 0x40000000U
typedef struct { uint32_t response; } SDMMC_TypeDef;
typedef struct {
  SDMMC_TypeDef *Instance;
  struct { uint32_t CardVersion, CardType; } SdCard;
} SD_HandleTypeDef;
volatile uint32_t g_sd_poweron_detail[4];
static uint32_t tick, polls, resets, cmd8_result, command_error;
static uint32_t ready_after=3, last_argument;
static int inconsistent_argument;
static uint32_t HAL_GetTick(void) { return tick; }
static void HAL_Delay(uint32_t ms) { tick+=ms; }
static uint32_t SDMMC_CmdGoIdleState(SDMMC_TypeDef *card)
{ (void)card; ++resets; return 0; }
static uint32_t SDMMC_CmdOperCond(SDMMC_TypeDef *card)
{ (void)card; return cmd8_result; }
static uint32_t SDMMC_CmdAppCommand(SDMMC_TypeDef *card,uint32_t arg)
{ (void)card; (void)arg; return 0; }
static uint32_t SDMMC_CmdAppOperCommand(SDMMC_TypeDef *card,uint32_t argument)
{
  if(polls && argument!=last_argument) inconsistent_argument=1;
  last_argument=argument;++polls;++tick;
  if(command_error) return command_error;
  /* A strict card stays busy for a reserved argument bit. Capacity bits
     alone are NOT sufficient to declare readiness (the screenshot case). */
  card->response=0x00FF8000U | (argument & SDMMC_HIGH_CAPACITY);
  if(!(argument & 0x80000000U) && polls>=ready_after)
    card->response|=0x80000000U;
  return 0;
}
static uint32_t SDMMC_GetResponse(SDMMC_TypeDef *card,uint32_t response)
{ (void)response; return card->response; }
'''

MAIN = r'''
#define CHECK(x) do { if(!(x)) { fprintf(stderr,"check failed at %d\n",__LINE__); return 1; } } while(0)
static void reset_mock(void)
{
  tick=polls=resets=cmd8_result=command_error=last_argument=0;
  ready_after=3;inconsistent_argument=0;
}
int main(void)
{
  SDMMC_TypeDef card={0};SD_HandleTypeDef hsd={.Instance=&card};
  reset_mock();
  CHECK(SD_PowerON(&hsd)==0);
  CHECK(last_argument==0x40100000U && !inconsistent_argument && polls==3);
  CHECK(hsd.SdCard.CardVersion==CARD_V2_X && hsd.SdCard.CardType==CARD_SDHC_SDXC);
  CHECK(g_sd_poweron_detail[0]==last_argument);
  CHECK(g_sd_poweron_detail[1]==0xC0FF8000U && g_sd_poweron_detail[2]==3);

  reset_mock();cmd8_result=SDMMC_ERROR_CMD_RSP_TIMEOUT;
  CHECK(SD_PowerON(&hsd)==0);
  CHECK(last_argument==0x00100000U && resets==2);
  CHECK(hsd.SdCard.CardVersion==CARD_V1_X && hsd.SdCard.CardType==CARD_SDSC);

  reset_mock();cmd8_result=0x00800000U; /* CRC/pattern failure is not a V1 card */
  CHECK(SD_PowerON(&hsd)==cmd8_result && polls==0);

  reset_mock();ready_after=UINT_MAX;
  CHECK(SD_PowerON(&hsd)==HAL_SD_ERROR_INVALID_VOLTRANGE);
  CHECK(g_sd_poweron_detail[1]==0x40FF8000U);
  CHECK(g_sd_poweron_detail[3]>=2000 && polls>0 && !inconsistent_argument);

  reset_mock();ready_after=UINT_MAX;tick=UINT_MAX-100U;
  CHECK(SD_PowerON(&hsd)==HAL_SD_ERROR_INVALID_VOLTRANGE);
  CHECK(g_sd_poweron_detail[3]>=2000); /* monotonic tick rollover */

  reset_mock();command_error=1;
  CHECK(SD_PowerON(&hsd)==HAL_SD_ERROR_UNSUPPORTED_FEATURE);
  puts("PASS: V1/V2 wire arguments, stable polling, real READY bit, bounded busy timeout, tick rollover and command errors");
  return 0;
}
'''


class PowerOnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(prefix="sd_poweron_")
        cls.addClassCleanup(cls.directory.cleanup)
        source = (ROOT / "Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_sd.c").read_text()
        start = source.index("static uint32_t SD_PowerON(SD_HandleTypeDef *hsd)\n{")
        end = source.index("\n}", start) + 2
        cls.function = source[start:end]
        # Use the actual vendor voltage-window macro, including its legacy bit31.
        header = (ROOT / "Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_ll_sdmmc.h").read_text()
        macro = next(line for line in header.splitlines()
                     if line.startswith("#define SDMMC_VOLTAGE_WINDOW_SD "))
        cls.prelude = PRELUDE + "\n" + macro + "\n"

    def compile_and_run(self, function, name):
        source = Path(self.directory.name) / f"{name}.c"
        binary = Path(self.directory.name) / name
        source.write_text(self.prelude + function + MAIN)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        str(source), "-o", str(binary)], check=True, capture_output=True)
        return subprocess.run([str(binary)], capture_output=True, text=True)

    def test_production_poweron(self):
        result = self.compile_and_run(self.function, "fixed")
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_legacy_reserved_bit_reproduces_failure(self):
        legacy = self.function.replace(
            "SDMMC_VOLTAGE_WINDOW_SD & 0x00FFFFFFU", "SDMMC_VOLTAGE_WINDOW_SD")
        self.assertNotEqual(legacy, self.function)
        result = self.compile_and_run(legacy, "legacy")
        self.assertNotEqual(result.returncode, 0)

    def test_dashboard_distinguishes_old_parameter_and_persistent_busy(self):
        class IO:
            argument = 0xC0100000

            def read_words(self, address, count):
                return {1: [1, 3, 0x01000000, 0, 0],
                        2: [5, 0x01000000, 41, 63, 0x40FF8000],
                        3: [self.argument, 0x40FF8000, 999, 2000]}[address]

        class Bridge:
            lock = threading.RLock()
            openocd = IO()

            def _matched_symbols(self):
                return {sd_logs.HEALTH_SYMBOL: 1, sd_logs.INIT_DETAIL_SYMBOL: 2,
                        sd_logs.POWERON_SYMBOL: 3}

        bridge = Bridge()
        logs = sd_logs.Logs(bridge)
        self.assertIn("参数含保留位", logs.list(0)["detail"])
        bridge.openocd.argument = 0x40100000
        detail = logs.list(0)["detail"]
        self.assertNotIn("参数含保留位", detail)
        self.assertIn("完全断电重插", detail)


if __name__ == "__main__":
    unittest.main()
