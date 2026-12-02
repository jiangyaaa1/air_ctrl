#ifndef VISION_UART_RX_H
#define VISION_UART_RX_H

#include "usart.h"
#include <stdint.h>

#define VISION_UART_RX_SIZE 4096u
/* The camera sends at 20 Hz and marks data stale after 300 ms. */
#define VISION_POSE_FRESH_MS 400u
enum { VISION_FRAME_FRD=0, VISION_FRAME_OPENCV=1 };

/* Raw rolling capture. DMA runs in circular mode, so the ring restarts at
 * offset zero after an error/restart and unread bytes are overwritten after
 * one lap. received_bytes counts only the current DMA lap. */
typedef struct {
  volatile uint8_t data[VISION_UART_RX_SIZE];
  volatile uint32_t write_pos;
  volatile uint32_t event_count;
  volatile uint32_t error_count;
  volatile uint32_t last_error;
  volatile uint32_t restart_count;
  volatile uint32_t generation;
  volatile uint8_t running;
  volatile uint32_t received_bytes;
  volatile uint32_t last_rx_ms;
} VisionUartRx;

/* Latest accepted XYZ line: FRD body-origin target or explicitly tagged CV
 * optical XYZ metres (right/down/forward). Written by service() in the
 * flight loop; read it from that same loop, never from an interrupt. */
typedef struct {
  uint32_t sequence;
  uint64_t timestamp_ns;
  uint32_t updates; /* increments once per accepted valid FRD frame */
  float x, y, z;
  uint32_t rx_ms;
  uint8_t valid;
  /* Optional same-image extension: (u-width/2)/fx, (v-height/2)/fy, depth m. */
  float image_error_x, image_error_y, optical_depth;
  uint8_t aim_valid;
  uint8_t coordinate_frame; /* FRD already compensated; CV optical XYZ raw */
} VisionPose;

/* Counters are main-loop only and are not part of the debugger snapshot. */
typedef struct {
  uint32_t frames, frd_frames, crc_errors, format_errors, other_frames;
  uint32_t dropped_lines, dropped_bytes, duplicate_frames;
  uint32_t ready_frames, camera_sessions, sync_requests, sync_replies, sync_accepted;
  uint32_t camera_ready; /* CRC-valid application traffic within the last 1500 ms */
  uint32_t optical_frames;
} VisionUartStats;

extern VisionUartRx g_vision_uart_rx;
extern VisionUartStats g_vision_uart_stats;

void vision_uart_rx_init(void);
void vision_uart_rx_service(void);
/* 由 core/System/Callback.c 转发 ReceiveToIdle DMA 的接收事件。 */
void vision_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size);
void vision_uart_rx_error(UART_HandleTypeDef *huart);
/* Drop the stored pose so bytes received before the waypoint gate opened
 * cannot be recorded afterwards. */
void vision_uart_rx_forget(void);
const VisionPose *vision_uart_rx_pose(void);
/* Copy the latest FRD frame for the SD task, independent of the waypoint gate. */
int vision_uart_rx_log_pose(VisionPose *snapshot);

#endif
