#include "board_log.h"
#include "sdmmc.h"

#include "main.h"
#include "flight_telemetry.h"
#include "flight_app.h"
#include "mavlink_log.h"
#include "vision_uart_rx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "ff.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define RTC_MAGIC 0x4c4f4731u
#define FIRST_EPOCH 1577836800u /* 2020-01-01 */
#define LAST_EPOCH 4102444800u  /* 2100-01-01 */
#define LOG_DIR "/LOGS"
#define LOG_PATH LOG_DIR "/"
#define NAME_SIZE 32
#define OUTPUT_SIZE 1024
#define SAMPLE_MS 200u
#define SYNC_MS 1000u
#define CAMERA_BUFFER_SIZE 32768u
#define CAMERA_SAMPLE_SIZE 4096u

enum { CMD_STATUS = 1, CMD_SET_TIME, CMD_LIST, CMD_STAT, CMD_READ, CMD_CLEAR };
enum { STORAGE_WAITING, STORAGE_ACTIVE, STORAGE_FAILED, STORAGE_STOPPED };
enum { CLOCK_UNKNOWN, CLOCK_SESSION, CLOCK_RTC };

/* SWD writes request fields first and publishes token last. Firmware publishes
 * reply token after the result and data. Only this task touches the filesystem. */
typedef struct {
  uint32_t token, command, offset, value;
  char name[NAME_SIZE];
} LogRequest;
typedef struct {
  uint32_t token, result, length, storage, clock;
  uint8_t data[OUTPUT_SIZE];
} LogResponse;
_Static_assert(sizeof(LogRequest) == 48 && offsetof(LogResponse, data) == 20,
               "SWD log protocol layout");
volatile LogRequest g_sd_log_request;
volatile LogResponse g_sd_log_response;

/* Read-only status for the dashboard, even during a blocking card command. */
volatile uint32_t g_sd_log_activity[3]; /* accepted token, command, stage */
volatile uint32_t g_sd_log_health[5]; /* phase, FatFs result, HAL error, storage, clock */

static FATFS fs;
static FIL output;
static RTC_HandleTypeDef rtc;
static char active_name[NAME_SIZE];
static uint8_t camera_buffer[CAMERA_BUFFER_SIZE];
static volatile uint32_t camera_head, camera_tail, camera_dropped;
static char sample_line[4096u + 2u * CAMERA_SAMPLE_SIZE];
static uint32_t epoch_at_sync, tick_at_sync;
static uint32_t storage, clock_source;
static uint32_t last_sync, last_sample, last_snapshot;
static uint32_t last_request, reset_flags;
static bool rtc_available;
static bool mounted;

static bool valid_epoch(uint32_t epoch)
{
  return epoch >= FIRST_EPOCH && epoch < LAST_EPOCH;
}

static bool utc(uint32_t epoch, struct tm *date)
{
  time_t value = (time_t)epoch;
  return valid_epoch(epoch) && gmtime_r(&value, date) != NULL;
}

static uint32_t rtc_epoch(void)
{
  RTC_TimeTypeDef time;
  RTC_DateTypeDef date;
  if (!rtc_available || HAL_RTCEx_BKUPRead(&rtc, RTC_BKP_DR0) != RTC_MAGIC ||
      HAL_RTC_GetTime(&rtc, &time, RTC_FORMAT_BIN) != HAL_OK ||
      HAL_RTC_GetDate(&rtc, &date, RTC_FORMAT_BIN) != HAL_OK ||
      date.Year < 20 || date.Month < 1 || date.Month > 12 ||
      date.Date < 1 || date.Date > 31 ||
      time.Hours > 23 || time.Minutes > 59 || time.Seconds > 59) return 0;
  static const uint16_t days_before_month[] = {0,31,59,90,120,151,181,212,243,273,304,334};
  unsigned year = 2000u + date.Year;
  unsigned days = (year - 1970u) * 365u + (year - 1969u) / 4u;
  days += days_before_month[date.Month - 1u] + date.Date - 1u;
  if (year % 4u == 0 && date.Month > 2) ++days;
  return days * 86400u + time.Hours * 3600u + time.Minutes * 60u + time.Seconds;
}

static uint32_t current_epoch(void)
{
  uint32_t saved = rtc_epoch();
  if (valid_epoch(saved)) return saved;
  return epoch_at_sync ? epoch_at_sync + (HAL_GetTick() - tick_at_sync) / 1000u : 0;
}

static void rtc_init(void)
{
  HAL_PWR_EnableBkUpAccess();
  uint32_t source = __HAL_RCC_GET_RTC_SOURCE();
  if (source && source != RCC_RTCCLKSOURCE_LSE) return;
  if (!__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY)) return;
  __HAL_RCC_RTC_CONFIG(RCC_RTCCLKSOURCE_LSE);
  __HAL_RCC_RTC_ENABLE();
  __HAL_RCC_RTC_CLK_ENABLE();
  rtc.Instance = RTC;
  rtc.Init.HourFormat = RTC_HOURFORMAT_24;
  rtc.Init.AsynchPrediv = 127;
  rtc.Init.SynchPrediv = 255;
  rtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  rtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  rtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  rtc_available = HAL_RTC_Init(&rtc) == HAL_OK;
  if (valid_epoch(rtc_epoch())) clock_source = CLOCK_RTC;
}

static void set_time(uint32_t epoch)
{
  struct tm date;
  if (!utc(epoch, &date)) return;
  epoch_at_sync = epoch;
  tick_at_sync = HAL_GetTick();
  clock_source = CLOCK_SESSION;
  if (!rtc_available) return;
  RTC_TimeTypeDef time = {
    .Hours = date.tm_hour, .Minutes = date.tm_min, .Seconds = date.tm_sec
  };
  RTC_DateTypeDef calendar = {
    .Year = date.tm_year - 100, .Month = date.tm_mon + 1, .Date = date.tm_mday,
    .WeekDay = date.tm_wday ? date.tm_wday : 7
  };
  HAL_RTCEx_BKUPWrite(&rtc, RTC_BKP_DR0, 0);
  if (HAL_RTC_SetTime(&rtc, &time, RTC_FORMAT_BIN) == HAL_OK &&
      HAL_RTC_SetDate(&rtc, &calendar, RTC_FORMAT_BIN) == HAL_OK) {
    HAL_RTCEx_BKUPWrite(&rtc, RTC_BKP_DR0, RTC_MAGIC);
    clock_source = CLOCK_RTC;
  }
}

DWORD get_fattime(void)
{
  struct tm date;
  if (!utc(current_epoch(), &date)) return (DWORD)(1u << 21 | 1u << 16);
  return (DWORD)((date.tm_year - 80) << 25 | (date.tm_mon + 1) << 21 |
                 date.tm_mday << 16 | date.tm_hour << 11 |
                 date.tm_min << 5 | date.tm_sec / 2);
}

static void file_path(char *path, const char *name)
{
  snprintf(path, sizeof(LOG_PATH) + NAME_SIZE, "%s%s", LOG_PATH, name);
}

static bool make_name(char *name, unsigned suffix, bool dated)
{
  struct tm date;
  uint32_t epoch = current_epoch();
  uint32_t uptime = HAL_GetTick() / 1000u;
  if (!dated || epoch < uptime || !utc(epoch - uptime, &date)) {
    snprintf(name, NAME_SIZE, "UNSYNC_%05u.CSV", suffix);
    return false;
  }
  char stamp[24];
  if (!strftime(stamp, sizeof(stamp), "%Y-%m-%d_%H-%M-%SZ", &date)) return false;
  snprintf(name, NAME_SIZE, "%.20s_%05u.CSV", stamp, suffix % 100000u);
  return true;
}

static bool allowed_name(const char *name)
{
  const char *pattern;
  if (strncmp(name, "maxicam_", 8) == 0)
    pattern = strncmp(name + 8, "UNSYNC_", 7) == 0
        ? "maxicam_UNSYNC_#####.LOG" : "maxicam_##############_####.LOG";
  else
    pattern = strncmp(name, "UNSYNC_", 7) == 0
        ? "UNSYNC_#####.CSV" : "####-##-##_##-##-##Z_#####.CSV";
  if (strlen(name) != strlen(pattern)) return false;
  for (; *pattern; ++pattern, ++name) {
    if (*pattern == '#') {
      if (*name < '0' || *name > '9') return false;
    } else if (*name != *pattern) {
      return false;
    }
  }
  return true;
}

static FRESULT append(const char *line)
{
  UINT written = 0;
  UINT size = strlen(line);
  FRESULT error = f_write(&output, line, size, &written);
  return error != FR_OK ? error : (written == size ? FR_OK : FR_DENIED);
}

/* Flight task queues raw USART2 bytes for the next CSV row. */
void board_log_camera_rx(const volatile uint8_t *data, uint32_t length)
{
  uint32_t head = camera_head;
  uint32_t room = CAMERA_BUFFER_SIZE - (head - camera_tail);
  __DMB();
  uint32_t count = length <= room ? length : room;
  for (uint32_t i = 0; i < count; ++i)
    camera_buffer[(head + i) % CAMERA_BUFFER_SIZE] = data[i];
  camera_dropped += length - count;
  __DMB();
  camera_head = head + count;
}

static FRESULT create_log(void)
{
  FRESULT error = f_mount(&fs, "", 1);
  if (error != FR_OK) return error;
  error = f_mkdir(LOG_DIR);
  if (error != FR_OK && error != FR_EXIST) return error;
  mounted = true;

  char path[sizeof(LOG_PATH) + NAME_SIZE];
  for (unsigned i = 0; i < 100000u; ++i) {
    make_name(active_name, i, clock_source != CLOCK_UNKNOWN);
    file_path(path, active_name);
    error = f_open(&output, path, FA_CREATE_NEW | FA_WRITE | FA_READ);
    if (error == FR_EXIST) continue;
    if (error != FR_OK) return error;
    error = append("uptime_ms,unix_utc_s,reset_flags,build_id,config_seq,sysid,armed,offboard,terminal,landing,mission_phase,waypoint,"
                 "relative_x_mm,relative_y_mm,relative_up_mm,heartbeat_age_ms,position_age_ms,"
                 "estimator_flags,uart_errors,rx_bytes,rx_frames,rx_gaps,last_status_hex,"
                 "arm_ack,mode_ack,landed_state,camera_events,camera_errors,camera_restarts,"
                 "safety_fault,safety_wait,safety_fault_ms,"
                 "bench_frd_valid,bench_ned_n_mm,bench_ned_e_mm,bench_ned_d_mm,"
                 "arm_request_count,rx_arm_acks,arm_ack_age_ms,"
                 "px4_z_ned_mm,home_z_ned_mm,trajectory_up_mm,"
                 "range_up_mm,height_error_mm,range_age_ms,"
                 "maxicam_vision_route,maxicam_vision_valid,maxicam_vision_age_ms,"
                 "maxicam_vision_frd_x_mm,maxicam_vision_frd_y_mm,maxicam_vision_frd_z_mm,"
                 "maxicam_vision_ned_n_mm,maxicam_vision_ned_e_mm,maxicam_vision_ned_d_mm,"
                 "maxicam_vision_control,maxicam_vision_target_frd_x_mm,maxicam_vision_target_frd_y_mm,"
                 "maxicam_vision_target_frd_z_mm,"
                 "maxicam_rx_ms,maxicam_rx_sequence,maxicam_rx_valid,"
                 "maxicam_rx_x_mm,maxicam_rx_y_mm,maxicam_rx_z_mm,"
                 "maxicam_dropped_bytes,"
                 "maxicam_image_ns,maxicam_image_px4_ns,maxicam_px4_offset_ns,maxicam_camera_offset_ns,"
                 "maxicam_gyro_time_usec,maxicam_fusion_status,maxicam_px4_sync,maxicam_camera_sync,"
                 "maxicam_image_age_ms,maxicam_attitude_boot_ms,maxicam_position_boot_ms,"
                 "maxicam_rollspeed_mrad_s,maxicam_pitchspeed_mrad_s,maxicam_yawspeed_mrad_s,"
                 "maxicam_gyro_x_mrad_s,maxicam_gyro_y_mrad_s,maxicam_gyro_z_mrad_s,"
                 "maxicam_relative_n_now_mm,maxicam_relative_e_now_mm,maxicam_relative_d_now_mm,"
                 "maxicam_yaw_target_mrad,maxicam_yaw_active,");
    if (error == FR_OK) error=append(nav_log_columns());
    if (error == FR_OK) error=append("maxicam_uart2_hex\r\n");
    return error == FR_OK ? f_sync(&output) : error;
  }
  return FR_EXIST;
}

static FRESULT rename_current(void)
{
  if (storage != STORAGE_ACTIVE || strncmp(active_name, "UNSYNC_", 7)) return FR_OK;
  char name[NAME_SIZE], old_path[sizeof(LOG_PATH) + NAME_SIZE], path[sizeof(LOG_PATH) + NAME_SIZE];
  file_path(old_path, active_name);
  FRESULT error = f_close(&output);
  if (error != FR_OK) return error;
  for (unsigned i = 0; i < 100000u; ++i) {
    if (!make_name(name, i, true)) break;
    file_path(path, name);
    error = f_rename(old_path, path);
    if (error == FR_EXIST) continue;
    if (error == FR_OK) strcpy(active_name, name);
    break;
  }
  file_path(path, active_name);
  error = f_open(&output, path, FA_OPEN_EXISTING | FA_WRITE | FA_READ);
  return error == FR_OK ? f_lseek(&output, f_size(&output)) : error;
}

/* Watch reads metres; the CSV stores millimetres rounded to the nearest
 * millimetre so a -0.173648 m component logs as -174, not -173. */
static long millimetres(float metre)
{
  return isfinite(metre) && fabsf(metre) < 2000000.0f ?
      (long)lroundf(metre * 1000.0f) : -2147483647L;
}

static FRESULT sample(void)
{
  uint32_t seq = g_flight_telemetry_seq;
  if (!seq || (seq & 1u) || seq == last_snapshot) return FR_OK;
  __DMB();
  FlightTelemetry t = g_flight_telemetry;
  __DMB();
  if (g_flight_telemetry_seq != seq) return FR_OK;
  uint32_t safety_seq = g_flight_safety_seq;
  if (safety_seq & 1u) return FR_OK;
  __DMB();
  FlightSafetyTelemetry safety = g_flight_safety;
  __DMB();
  if (g_flight_safety_seq != safety_seq || g_flight_telemetry_seq != seq) return FR_OK;
  /* The writer publishes telemetry just before safety; reject a cross-task
   * read in the small interval between those two publications. */
  if (safety.nav_log.snapshot_ms != t.now_ms) return FR_OK;
  char status_hex[2 * sizeof(t.last_status) + 1];
  const char hex[] = "0123456789abcdef";
  size_t n = 0;
  for (size_t i = 0; i < sizeof(t.last_status) && t.last_status[i]; ++i) {
    unsigned ch = (unsigned char)t.last_status[i];
    status_hex[n++] = hex[ch >> 4];
    status_hex[n++] = hex[ch & 15u];
  }
  status_hex[n] = 0;
  VisionPose camera = {0};
  if (!vision_uart_rx_log_pose(&camera)) return FR_OK;
  last_snapshot = seq;
  int length = snprintf(sample_line, sizeof(sample_line) - 2u * CAMERA_SAMPLE_SIZE,
      "%lu,%lu,%08lx,%08lx,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%lu,%lu,%08lx,%08lx,%lu,%lu,%lu,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,"
      "%lu,%ld,%ld,%ld,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%lu,"
      "%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld,%ld,%ld,"
      "%lu,%lu,%lu,%ld,%ld,%ld,%lu,",
      t.now_ms, current_epoch(), reset_flags, t.build_id, t.config_applied_seq, t.target_sysid, t.armed,
      t.offboard, t.terminal, t.landing, t.mission_phase, t.waypoint_index,
      millimetres(t.relative_x), millimetres(t.relative_y), millimetres(t.relative_up),
      t.heartbeat_age_ms, t.position_age_ms, t.estimator_flags, t.uart_error_code,
      t.rx_bytes, t.rx_frames, g_mavlog_state.rx_gaps, status_hex,
      t.last_arm_ack_result, t.last_mode_ack_result, t.landed_state,
      g_vision_uart_rx.event_count, g_vision_uart_rx.error_count, g_vision_uart_rx.restart_count,
      safety.fault, safety.waiting, safety.fault_ms, safety.bench_frd_valid,
      millimetres(safety.bench_ned_n), millimetres(safety.bench_ned_e),
      millimetres(safety.bench_ned_d),
      t.arm_request_count, t.rx_arm_acks, t.arm_ack_age_ms,
      millimetres(t.z), millimetres(t.home_z), millimetres(t.setpoint_up),
      millimetres(safety.measured_up), millimetres(safety.height_error),
      safety.range_age_ms,
      safety.vision_route_complete, safety.vision_valid, safety.vision_age_ms,
      millimetres(safety.vision_frd_x), millimetres(safety.vision_frd_y),
      millimetres(safety.vision_frd_z), millimetres(safety.vision_ned_n),
      millimetres(safety.vision_ned_e), millimetres(safety.vision_ned_d),
      safety.vision_control, millimetres(safety.vision_raw_x),
      millimetres(safety.vision_raw_y),
      millimetres(safety.vision_raw_z),
      camera.rx_ms, camera.sequence, (unsigned long)camera.valid,
      millimetres(camera.x), millimetres(camera.y), millimetres(camera.z),
      camera_dropped + g_vision_uart_stats.dropped_bytes);
  if (length <= 0 || (size_t)length + 3u > sizeof(sample_line) - 2u * CAMERA_SAMPLE_SIZE)
    return FR_INT_ERR;
  char stamps[5][22];
  nav_format_u64(stamps[0],camera.timestamp_ns);
  nav_format_i64(stamps[1],safety.nav_image_px4_ns);
  nav_format_i64(stamps[2],safety.nav_px4_offset_ns);
  nav_format_i64(stamps[3],safety.nav_camera_offset_ns);
  nav_format_u64(stamps[4],safety.nav_imu_time_usec);
  size_t room=sizeof(sample_line)-2u*CAMERA_SAMPLE_SIZE-(size_t)length-3u;
  int extra=snprintf(sample_line+length,room,
    "%s,%s,%s,%s,%s,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,",
    stamps[0],stamps[1],stamps[2],stamps[3],stamps[4],
    safety.nav_status,safety.nav_px4_sync,safety.nav_camera_sync,safety.nav_image_age_ms,
    safety.nav_attitude_ms,safety.nav_position_ms,
    millimetres(safety.nav_rates[0]),millimetres(safety.nav_rates[1]),millimetres(safety.nav_rates[2]),
    millimetres(safety.nav_gyro[0]),millimetres(safety.nav_gyro[1]),millimetres(safety.nav_gyro[2]),
    millimetres(safety.nav_relative_now[0]),millimetres(safety.nav_relative_now[1]),millimetres(safety.nav_relative_now[2]),
    millimetres(safety.nav_yaw_target),safety.nav_yaw_active);
  if(extra<0 || (size_t)extra>=room) return FR_INT_ERR;
  length+=extra;
  room=sizeof(sample_line)-2u*CAMERA_SAMPLE_SIZE-(size_t)length-3u;
  extra=nav_log_csv(sample_line+length,room,&safety.nav_log);
  if(extra<0) return FR_INT_ERR;
  length+=extra;
  uint32_t tail = camera_tail;
  uint32_t count = camera_head - tail;
  __DMB();
  if (count > CAMERA_SAMPLE_SIZE) count = CAMERA_SAMPLE_SIZE;
  for (uint32_t i = 0; i < count; ++i) {
    uint8_t byte = camera_buffer[(tail + i) % CAMERA_BUFFER_SIZE];
    sample_line[length++] = hex[byte >> 4];
    sample_line[length++] = hex[byte & 15u];
  }
  __DMB();
  camera_tail = tail + count;
  sample_line[length++] = '\r';
  sample_line[length++] = '\n';
  sample_line[length] = 0;
  return append(sample_line);
}

static FRESULT list_logs(uint32_t offset, uint8_t *data, uint32_t *length)
{
  DIR directory;
  g_sd_log_activity[2] = 2u;
  FRESULT error = f_opendir(&directory, LOG_DIR);
  if (error != FR_OK) return error;
  FILINFO entry;
  uint32_t index = 0;
  g_sd_log_activity[2] = 3u;
  uint32_t started = HAL_GetTick();
  while (*length + NAME_SIZE <= OUTPUT_SIZE) {
    if (HAL_GetTick() - started >= 4000u) { error = FR_TIMEOUT; break; }
    error = f_readdir(&directory, &entry);
    if (error != FR_OK || !entry.fname[0]) break;
    if ((entry.fattrib & AM_DIR) || !allowed_name(entry.fname)) continue;
    if (index++ < offset) continue;
    size_t n = strlen(entry.fname);
    memcpy(data + *length, entry.fname, n);
    data[*length + n] = '\n';
    *length += n + 1;
  }
  g_sd_log_activity[2] = 4u;
  FRESULT closed = f_closedir(&directory);
  return error == FR_OK ? closed : error;
}

static FRESULT clear_logs(uint32_t *deleted)
{
  if (!mounted) return FR_NOT_READY;

  /* Stop sampling for this boot even if an I/O error interrupts deletion. */
  storage = STORAGE_STOPPED;
  FRESULT error = output.obj.fs != NULL ? f_close(&output) : FR_OK;
  if (error != FR_OK) return error;

  DIR directory;
  error = f_opendir(&directory, LOG_DIR);
  if (error != FR_OK) return error;
  FILINFO entry;
  char path[sizeof(LOG_PATH) + NAME_SIZE];
  g_sd_log_activity[2] = 5u;
  for (;;) {
    error = f_readdir(&directory, &entry);
    if (error != FR_OK || !entry.fname[0]) break;
    if ((entry.fattrib & AM_DIR) || !allowed_name(entry.fname)) continue;
    file_path(path, entry.fname);
    error = f_unlink(path);
    if (error != FR_OK) break;
    ++*deleted;
    vTaskDelay(1);
  }
  FRESULT closed = f_closedir(&directory);
  return error == FR_OK ? closed : error;
}

static FRESULT read_log(const LogRequest *request, uint8_t *data, uint32_t *length)
{
  char path[sizeof(LOG_PATH) + NAME_SIZE];
  if (!allowed_name(request->name)) return FR_INVALID_NAME;
  file_path(path, request->name);
  FIL reader;
  bool active = storage == STORAGE_ACTIVE && !strcmp(active_name, request->name);
  FIL *file = active ? &output : &reader;
  FRESULT error = active ? f_sync(file) : f_open(file, path, FA_READ);
  if (error != FR_OK) {
    if (active) storage = STORAGE_FAILED;
    return error;
  }
  FSIZE_t size = f_size(file);
  if (request->command == CMD_STAT) {
    memcpy(data, &size, sizeof(size));
    *length = sizeof(size);
  } else if (request->offset < size) {
    error = f_lseek(file, request->offset);
    if (error == FR_OK) {
      UINT count = 0;
      error = f_read(file, data, OUTPUT_SIZE, &count);
      *length = count;
    }
  }
  FRESULT finish = active ? f_lseek(file, size) : f_close(file);
  if (active && (error != FR_OK || finish != FR_OK)) storage = STORAGE_FAILED;
  return error == FR_OK ? finish : error;
}

static void respond(void)
{
  uint32_t token = g_sd_log_request.token;
  if (!token || token == last_request) return;
  __DMB();
  LogRequest request = g_sd_log_request;
  __DMB();
  if (g_sd_log_request.token != token || request.token != token) return;
  request.name[NAME_SIZE - 1] = 0;
  uint8_t data[OUTPUT_SIZE] = {0};
  uint32_t length = 0;
  FRESULT error = FR_OK;
  g_sd_log_activity[0] = token;
  g_sd_log_activity[1] = request.command;
  g_sd_log_activity[2] = 1u;
  switch (request.command) {
    case CMD_STATUS: break;
    case CMD_SET_TIME:
      if (!valid_epoch(request.value)) { error = FR_INVALID_PARAMETER; break; }
      set_time(request.value);
      error = rename_current();
      if (error != FR_OK) storage = STORAGE_FAILED;
      break;
    case CMD_LIST:
      error = mounted ? list_logs(request.offset, data, &length) : FR_NOT_READY;
      break;
    case CMD_STAT:
    case CMD_READ:
      error = mounted ? read_log(&request, data, &length) : FR_NOT_READY;
      break;
    case CMD_CLEAR: {
      uint32_t deleted = 0;
      error = clear_logs(&deleted);
      memcpy(data, &deleted, sizeof(deleted));
      length = sizeof(deleted);
      break;
    }
    default: error = FR_INVALID_PARAMETER;
  }
  for (uint32_t i = 0; i < (length + 3u) / 4u * 4u; ++i)
    g_sd_log_response.data[i] = data[i];
  g_sd_log_response.result = error;
  g_sd_log_response.length = length;
  g_sd_log_response.clock = clock_source;
  g_sd_log_response.storage = storage;
  __DMB();
  last_request = g_sd_log_response.token = token;
  g_sd_log_activity[2] = 0u;
}

static void logger(void *argument)
{
  (void)argument;
  g_sd_log_health[0] = 1u;
  HAL_PWR_EnableBkUpAccess();
  uint32_t rtc_source = __HAL_RCC_GET_RTC_SOURCE();
  if (rtc_source == 0u || rtc_source == RCC_RTCCLKSOURCE_LSE) SET_BIT(RCC->BDCR, RCC_BDCR_LSEON);
  uint32_t next_mount = 0;
  bool rtc_attempted = false;
  for (;;) {
    respond();
    uint32_t now = HAL_GetTick();
    if (!rtc_attempted && __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY)) {
      rtc_attempted = true;
      rtc_init();
      if (clock_source == CLOCK_RTC && rename_current() != FR_OK)
        storage = STORAGE_FAILED;
      else if (rtc_available && clock_source == CLOCK_SESSION)
        set_time(current_epoch());
    }
    if (storage == STORAGE_WAITING && (int32_t)(now - next_mount) >= 0) {
      g_sd_log_health[0] = 2u;
      FRESULT error = create_log();
      g_sd_log_health[1] = error;
      g_sd_log_health[2] = hsd2.ErrorCode;
      if (error == FR_OK) {
        storage = STORAGE_ACTIVE;
      } else if (mounted) {
        storage = STORAGE_FAILED;
      }
      last_sync = HAL_GetTick();
      next_mount = last_sync + 2000u;
    }
    respond();
    if (storage == STORAGE_ACTIVE && now - last_sample >= SAMPLE_MS) {
      last_sample = now;
      if (sample() != FR_OK) storage = STORAGE_FAILED;
    }
    now = HAL_GetTick();
    if (storage == STORAGE_ACTIVE && now - last_sync >= SYNC_MS) {
      if (f_sync(&output) != FR_OK) storage = STORAGE_FAILED;
      last_sync = now;
    }
    g_sd_log_health[3] = storage;
    g_sd_log_health[4] = clock_source;
    g_sd_log_health[0] = 1u;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void vApplicationGetIdleTaskMemory(StaticTask_t **task, StackType_t **stack, uint32_t *size)
{
  static StaticTask_t idle;
  static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
  *task = &idle;
  *stack = idle_stack;
  *size = configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  (void)name;
  Error_Handler();
}

void board_log_tick(void)
{
  extern void xPortSysTickHandler(void);
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) xPortSysTickHandler();
}

void board_log_start(void (*flight_task)(void *))
{
  static StaticTask_t flight, storage_task;
  static StackType_t flight_stack[2048], storage_stack[3072];
  reset_flags = RCC->RSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* At equal priority the 1 ms preemptive tick gives flight CPU time even
   * during a slow card call. The UART and DMA IRQs preempt both tasks. */
  configASSERT(xTaskCreateStatic(flight_task, "flight", 2048, NULL, 2, flight_stack, &flight));
  configASSERT(xTaskCreateStatic(logger, "sd-log", 3072, NULL, 2, storage_stack, &storage_task));
  vTaskStartScheduler();
}
