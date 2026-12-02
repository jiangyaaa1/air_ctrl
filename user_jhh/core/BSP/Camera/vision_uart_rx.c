#include "vision_uart_rx.h"
#include "board_log.h"
#include "nav_fusion.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

/* Wire format sent by the camera (see vision_fly_detect/io/uart_protocol.cpp):
 *   XYZ,sequence,timestamp_ns,valid,frame,x,y,z[,ex,ey,depth]*HHHH\r\n
 * The original 8 fields remain readable; image servo requires all 11.
 * Helpers used here are copied to the camera's settings only through the
 * CRC/axis definitions, so keep them in sync with that project. */

VisionUartRx g_vision_uart_rx __attribute__((section(".uart_dma")));
VisionUartStats g_vision_uart_stats;
static VisionPose pose;
static volatile VisionPose log_pose;
static volatile uint32_t log_pose_seq;

static volatile uint8_t restart_requested;
static uint32_t last_start_ms;

#define VISION_LINE_MAX 255u
static char line_buf[VISION_LINE_MAX];
static uint16_t line_len;
static uint8_t line_drop;
static uint32_t consumed_bytes;
static uint32_t seen_generation;
static uint16_t crc16_ccitt(const char *data, uint32_t length);
static uint64_t last_image_ns;
static uint32_t last_sync_ms, sync_tx_started_ms;
static uint32_t camera_ready_ms;
static uint64_t camera_session_ns;
static char sync_tx[80]; /* owned until HAL finishes the interrupt-driven TX */

static void camera_sync_service(void)
{
  uint32_t now=HAL_GetTick();
  if(huart2.gState!=HAL_UART_STATE_READY) {
    if(sync_tx_started_ms && (uint32_t)(now-sync_tx_started_ms)>50u) {
      HAL_UART_AbortTransmit_IT(&huart2);
      nav_reset_camera();sync_tx_started_ms=0;
    }
    return;
  }
  sync_tx_started_ms=0;
  if (!g_vision_uart_stats.camera_ready ||
      (uint32_t)(now-camera_ready_ms)>1500u) {
    if (g_vision_uart_stats.camera_ready) {
      nav_reset_camera();pose.valid=0;
    }
    g_vision_uart_stats.camera_ready=0;
    return;
  }
  if(last_sync_ms && (uint32_t)(now-last_sync_ms)<200u) return;
  int64_t ns=nav_now_ns(now);
  char stamp[21];nav_format_u64(stamp,(uint64_t)ns);
  int len=snprintf(sync_tx,sizeof(sync_tx),"SYNC,%s",stamp);
  if(len<=0 || (unsigned)len+8u>sizeof(sync_tx)) return;
  uint16_t crc=crc16_ccitt(sync_tx,(uint32_t)len);
  len+=snprintf(sync_tx+len,sizeof(sync_tx)-(unsigned)len,"*%04X\r\n",crc);
  nav_sync_begin(&g_nav_fusion.camera_clock,ns);
  if(HAL_UART_Transmit_IT(&huart2,(uint8_t *)sync_tx,(uint16_t)len)==HAL_OK) {
    ++g_vision_uart_stats.sync_requests;
    last_sync_ms=now;sync_tx_started_ms=now;
  } else g_nav_fusion.camera_clock.pending_ns=0;
}


static uint16_t crc16_ccitt(const char *data, uint32_t length)
{
  uint16_t crc = 0xffffu;
  for (uint32_t i = 0; i < length; ++i) {
    crc ^= (uint16_t)((uint16_t)(uint8_t)data[i] << 8);
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                            : (uint16_t)(crc << 1);
  }
  return crc;
}

static int token_is(const char *text, uint16_t length, const char *literal)
{
  uint16_t i = 0;
  for (; i < length && literal[i] != '\0'; ++i)
    if (text[i] != literal[i]) return 0;
  return i == length && literal[i] == '\0';
}

static int parse_u64(const char *text, uint16_t length, uint64_t *value)
{
  if (length == 0u) return 0;
  uint64_t result = 0u;
  for (uint16_t i = 0; i < length; ++i) {
    if (text[i] < '0' || text[i] > '9') return 0;
    unsigned digit = (unsigned)(text[i] - '0');
    if (result > (UINT64_MAX - digit) / 10u) return 0;
    result = result * 10u + digit;
  }
  *value = result;
  return 1;
}

static int parse_hex4(const char *text, uint16_t *value)
{
  uint16_t result = 0u;
  for (int i = 0; i < 4; ++i) {
    char c = text[i];
    unsigned digit;
    if (c >= '0' && c <= '9') digit = (unsigned)(c - '0');
    else if (c >= 'A' && c <= 'F') digit = (unsigned)(c - 'A' + 10);
    else if (c >= 'a' && c <= 'f') digit = (unsigned)(c - 'a' + 10);
    else return 0;
    result = (uint16_t)((result << 4) | digit);
  }
  *value = result;
  return 1;
}

static int parse_float(const char *text, uint16_t length, float *value)
{
  uint32_t i = 0u;
  int negative = 0;
  int digits = 0;
  int32_t exponent = 0;
  double result = 0.0;
  if (i < length && (text[i] == '+' || text[i] == '-')) {
    negative = text[i] == '-';
    ++i;
  }
  while (i < length && text[i] >= '0' && text[i] <= '9') {
    result = result * 10.0 + (double)(text[i] - '0');
    if (++digits > 18) return 0;
    ++i;
  }
  if (i < length && text[i] == '.') {
    ++i;
    while (i < length && text[i] >= '0' && text[i] <= '9') {
      result = result * 10.0 + (double)(text[i] - '0');
      --exponent;
      if (++digits > 18) return 0;
      ++i;
    }
  }
  if (digits == 0) return 0;
  if (i < length && (text[i] == 'e' || text[i] == 'E')) {
    int exponent_negative = 0;
    int exponent_digits = 0;
    int32_t explicit_exponent = 0;
    ++i;
    if (i < length && (text[i] == '+' || text[i] == '-')) {
      exponent_negative = text[i] == '-';
      ++i;
    }
    while (i < length && text[i] >= '0' && text[i] <= '9') {
      explicit_exponent = explicit_exponent * 10 + (text[i] - '0');
      if (explicit_exponent > 100) return 0;
      ++exponent_digits;
      ++i;
    }
    if (exponent_digits == 0) return 0;
    exponent += exponent_negative ? -explicit_exponent : explicit_exponent;
  }
  if (i != length) return 0;
  if (exponent > 38 || exponent < -45) return 0;
  while (exponent > 0) { result *= 10.0; --exponent; }
  while (exponent < 0) { result /= 10.0; ++exponent; }
  if (!isfinite(result) || result > 3.4e38) return 0;
  *value = negative ? (float)-result : (float)result;
  return 1;
}

static void publish_log_pose(void)
{
  ++log_pose_seq;
  __DMB();
  log_pose = pose;
  __DMB();
  ++log_pose_seq;
}

static void pose_lost(uint32_t sequence, uint64_t timestamp_ns)
{
  pose.sequence = sequence;
  pose.timestamp_ns = timestamp_ns;
  pose.x = pose.y = pose.z = 0.0f;
  pose.rx_ms = HAL_GetTick();
  pose.valid = 0u;
  pose.aim_valid = 0u;
  publish_log_pose();
}

static void process_line(const char *text, uint16_t length)
{
  const char *star = memchr(text, '*', length);
  if (star == NULL || (uint32_t)(text + length - star - 1) != 4u) {
    ++g_vision_uart_stats.format_errors;
    return;
  }
  uint16_t expected_crc;
  if (!parse_hex4(star + 1, &expected_crc)) {
    ++g_vision_uart_stats.format_errors;
    return;
  }
  if (crc16_ccitt(text, (uint32_t)(star - text)) != expected_crc) {
    ++g_vision_uart_stats.crc_errors;
    return;
  }
  const char *field[12];
  uint16_t field_len[12];
  uint32_t count = 0u;
  const char *start = text;
  for (const char *cursor = text; cursor <= star; ++cursor) {
    if (cursor == star || *cursor == ',') {
      if (count == 12u) {
        ++g_vision_uart_stats.format_errors;
        return;
      }
      field[count] = start;
      field_len[count] = (uint16_t)(cursor - start);
      ++count;
      start = cursor + 1;
    }
  }
  if(count==2u && token_is(field[0],field_len[0],"READY")) {
    uint64_t session;
    if(!parse_u64(field[1],field_len[1],&session) || !session || session>INT64_MAX/4) {
      ++g_vision_uart_stats.format_errors;return;
    }
    if(session!=camera_session_ns) {
      camera_session_ns=session;
      ++g_vision_uart_stats.camera_sessions;
      nav_reset_camera();pose.valid=0;last_image_ns=0;last_sync_ms=0;
    }
    ++g_vision_uart_stats.ready_frames;
    camera_ready_ms=HAL_GetTick();g_vision_uart_stats.camera_ready=1;
    return;
  }
  if(count==10u && token_is(field[0],field_len[0],"SYNC")) {
    ++g_vision_uart_stats.sync_replies;
    uint64_t t1,t2,t3;
    float t[3],f[3];
    if(!parse_u64(field[1],field_len[1],&t1) || !parse_u64(field[2],field_len[2],&t2) ||
       !parse_u64(field[3],field_len[3],&t3) || t1>INT64_MAX || t2>INT64_MAX || t3>INT64_MAX) return;
    for(unsigned k=0;k<3;++k)
      if(!parse_float(field[k+4],field_len[k+4],&t[k]) ||
         !parse_float(field[k+7],field_len[k+7],&f[k])) return;
    NavClock *clock=&g_nav_fusion.camera_clock;
    if(nav_sync_finish(clock,(int64_t)t1,(int64_t)t2,(int64_t)t3,nav_now_ns(HAL_GetTick()))) {
      ++g_vision_uart_stats.sync_accepted;
      if(clock->samples==1u) { last_image_ns=0;pose.valid=0; }
      if(!nav_mount(t,f)) nav_reset_camera();
    }
    return;
  }
  if ((count != 8u && count != 11u) || !token_is(field[0], field_len[0], "XYZ")) {
    ++g_vision_uart_stats.format_errors;
    return;
  }
  uint64_t sequence, timestamp_ns;
  if (!parse_u64(field[1], field_len[1], &sequence) ||
      sequence>UINT32_MAX || !parse_u64(field[2], field_len[2], &timestamp_ns) ||
      timestamp_ns==0 || timestamp_ns>INT64_MAX/4 ||
      field_len[3] != 1u || (field[3][0] != '0' && field[3][0] != '1')) {
    ++g_vision_uart_stats.format_errors;
    return;
  }
  ++g_vision_uart_stats.frames;
  int optical=token_is(field[4],field_len[4],"CV");
  if (!optical && !token_is(field[4], field_len[4], "FRD")) {
    /* Only explicitly tagged CV permits board-side camera extrinsics. */
    ++g_vision_uart_stats.other_frames;
    return;
  }
  /* Legacy camera applications already send XYZ when no target is visible.
   * Never probe the boot console before an application frame arrives. */
  camera_ready_ms=HAL_GetTick();g_vision_uart_stats.camera_ready=1;
  int valid = field[3][0] == '1';
  if (!valid) {
    /* The target left the camera: stop reusing the previous vector. */
    pose_lost((uint32_t)sequence, timestamp_ns);
    return;
  }
  /* Sending one image repeatedly must not make an old observation fresh.
   * Sender sequence counts transmissions; timestamp identifies the image. */
  if(timestamp_ns<=last_image_ns) { ++g_vision_uart_stats.duplicate_frames;return; }
  float x, y, z;
  if (!parse_float(field[5], field_len[5], &x) ||
      !parse_float(field[6], field_len[6], &y) ||
      !parse_float(field[7], field_len[7], &z)) {
    ++g_vision_uart_stats.format_errors;
    pose_lost((uint32_t)sequence, timestamp_ns);
    return;
  }
  float ex=0.0f,ey=0.0f,depth=0.0f;
  if (count == 11u &&
      (!parse_float(field[8],field_len[8],&ex) ||
       !parse_float(field[9],field_len[9],&ey) ||
       !parse_float(field[10],field_len[10],&depth) ||
       fabsf(ex)>8.0f || fabsf(ey)>8.0f || depth<=0.0f || depth>100.0f)) {
    ++g_vision_uart_stats.format_errors;
    pose_lost((uint32_t)sequence,timestamp_ns);
    return;
  }
  last_image_ns=timestamp_ns;
  pose.sequence = (uint32_t)sequence;
  pose.timestamp_ns = timestamp_ns;
  pose.x = x;
  pose.y = y;
  pose.z = z;
  pose.rx_ms = HAL_GetTick();
  pose.valid = 1u;
  pose.coordinate_frame=optical ? VISION_FRAME_OPENCV:VISION_FRAME_FRD;
  pose.image_error_x=ex;pose.image_error_y=ey;pose.optical_depth=depth;
  pose.aim_valid=count==11u;
  ++pose.updates;
  if(optical) ++g_vision_uart_stats.optical_frames;
  else ++g_vision_uart_stats.frd_frames;
  publish_log_pose();
}

static void consume_received(void)
{
  uint32_t generation = g_vision_uart_rx.generation;
  if (generation != seen_generation) {
    seen_generation = generation;
    consumed_bytes = 0u;
    line_len = 0u;
    line_drop = 0u;
  }
  uint32_t available = g_vision_uart_rx.received_bytes;
  if (available < consumed_bytes) {
    /* A restart reset the count between snapshots. */
    consumed_bytes = 0u;
    line_len = 0u;
    line_drop = 0u;
    available = g_vision_uart_rx.received_bytes;
  }
  available -= consumed_bytes;
  if (available > VISION_UART_RX_SIZE - 1u) {
    uint32_t lost = available - (VISION_UART_RX_SIZE - 1u);
    g_vision_uart_stats.dropped_bytes += lost;
    consumed_bytes += lost;
    available = VISION_UART_RX_SIZE - 1u;
    line_len = 0u;
    line_drop = 0u;
  }
  while (available != 0u) {
    uint32_t index = consumed_bytes % VISION_UART_RX_SIZE;
    uint32_t chunk = VISION_UART_RX_SIZE - index;
    if (chunk > available) chunk = available;
    board_log_camera_rx(g_vision_uart_rx.data + index, chunk);
    for (uint32_t i = 0; i < chunk; ++i) {
      char c = (char)g_vision_uart_rx.data[index + i];
      if (c == '\n') {
        uint16_t length = line_len;
        while (length != 0u && line_buf[length - 1u] == '\r') --length;
        if (!line_drop && length != 0u) process_line(line_buf, length);
        line_len = 0u;
        line_drop = 0u;
      } else if (!line_drop) {
        if (line_len < VISION_LINE_MAX) {
          line_buf[line_len++] = c;
        } else {
          line_drop = 1u;
          ++g_vision_uart_stats.dropped_lines;
        }
      }
    }
    consumed_bytes += chunk;
    available -= chunk;
  }
}

static void start_receive(void)
{
  HAL_StatusTypeDef result;
  last_start_ms = HAL_GetTick();
  /* Start a fresh lap: the consumer sees the new generation and restarts
   * at ring offset zero. */
  __disable_irq();
  g_vision_uart_rx.write_pos = 0u;
  g_vision_uart_rx.received_bytes = 0u;
  ++g_vision_uart_rx.generation;
  restart_requested = 0u;
  __enable_irq();
  result = HAL_UARTEx_ReceiveToIdle_DMA(&huart2,
      (uint8_t *)g_vision_uart_rx.data, VISION_UART_RX_SIZE);
  if (result == HAL_OK && !restart_requested) {
    g_vision_uart_rx.running = 1u;
  } else {
    g_vision_uart_rx.running = 0u;
    restart_requested = 1u;
    ++g_vision_uart_rx.error_count;
    g_vision_uart_rx.last_error = huart2.ErrorCode;
  }
}

void vision_uart_rx_init(void)
{
  memset(&g_vision_uart_rx, 0, sizeof(g_vision_uart_rx));
  memset(&g_vision_uart_stats, 0, sizeof(g_vision_uart_stats));
  memset(&pose, 0, sizeof(pose));
  line_len = 0u;
  line_drop = 0u;
  consumed_bytes = 0u;
  seen_generation = 0u;
  last_image_ns=0;last_sync_ms=0;sync_tx_started_ms=0;
  camera_ready_ms=0;camera_session_ns=0;
  nav_reset_camera();
  start_receive();
}

void vision_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
  /* Called for USART2 only: huart8 uses its own half/full callbacks. */
  if (huart != &huart2 || restart_requested) return;
  if (size == 0u || size > VISION_UART_RX_SIZE) return;
  /* Keep both half/full DMA interrupts: a continuous stream may never idle.
   * Sample the DMA cursor so a pending half/full callback cannot move the
   * cursor back after an IDLE callback has already observed later bytes. */
  uint32_t remaining = __HAL_DMA_GET_COUNTER(huart->hdmarx);
  if (remaining > VISION_UART_RX_SIZE) return;
  uint32_t pos = (VISION_UART_RX_SIZE - remaining) % VISION_UART_RX_SIZE;
  uint32_t previous = g_vision_uart_rx.write_pos;
  uint32_t received = (pos + VISION_UART_RX_SIZE - previous) % VISION_UART_RX_SIZE;
  if (received != 0u) {
    g_vision_uart_rx.received_bytes += received;
    g_vision_uart_rx.last_rx_ms = HAL_GetTick();
    g_vision_uart_rx.write_pos = pos;
  }
  ++g_vision_uart_rx.event_count;
}

void vision_uart_rx_error(UART_HandleTypeDef *huart)
{
  if (huart != &huart2) return;
  g_vision_uart_rx.last_error = huart->ErrorCode;
  ++g_vision_uart_rx.error_count;
  g_vision_uart_rx.running = 0u;
  restart_requested = 1u;
}

void vision_uart_rx_service(void)
{
  if (restart_requested) {
    if ((uint32_t)(HAL_GetTick() - last_start_ms) < 100u) return;
    /* Recover in the main loop after the HAL's DMA error/abort IRQ completes.
     * A restart begins a new capture at offset zero; old bytes are not read. */
    if (huart2.hdmarx->State == HAL_DMA_STATE_ABORT) return;
    if (HAL_UART_AbortReceive(&huart2) != HAL_OK) return;
    ++g_vision_uart_rx.restart_count;
    g_vision_uart_stats.camera_ready=0;
    nav_reset_camera();pose.valid=0;
    start_receive();
    return;
  }
  consume_received();
  camera_sync_service();
}

void vision_uart_rx_forget(void)
{
  /* Keep the frame counter monotonic so a fusion performed at the route
   * edge is not mistaken for the next frame. */
  uint32_t updates = pose.updates;
  memset(&pose, 0, sizeof(pose));
  pose.updates = updates;
}

const VisionPose *vision_uart_rx_pose(void)
{
  return &pose;
}

int vision_uart_rx_log_pose(VisionPose *snapshot)
{
  uint32_t seq = log_pose_seq;
  if (seq & 1u) return 0;
  __DMB();
  *snapshot = log_pose;
  __DMB();
  return seq == log_pose_seq;
}
