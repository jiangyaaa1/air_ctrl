#!/usr/bin/env python3
"""Local flight configuration, mission resume, and telemetry dashboard.

Run: python3 web/server.py. It binds loopback only. The debug bridge talks to
the OpenOCD Tcl RPC socket started by Cortex-Debug. The resume endpoint only
signals a landed, disarmed STM32 mission; PX4 arming checks remain in force.
"""
from __future__ import annotations

import errno
import json
import math
import os
import re
import secrets
import shutil
import socket
import struct
import subprocess
import threading
import tempfile
import time
from functools import lru_cache
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

if __package__:
    from .code_catalog import build_catalog
    from . import mavlink_recording
    from . import mavlink_flash, sd_logs
    from .openocd_session import project_openocd_sessions
else:
    from code_catalog import build_catalog
    import mavlink_recording
    import mavlink_flash
    import sd_logs
    from openocd_session import project_openocd_sessions

ROOT = Path(__file__).resolve().parents[1]
WEB = Path(__file__).resolve().parent
CONFIG_PATH = WEB / "config.json"
HEADER_PATH = ROOT / "user_jhh/core/APP/Config/flight_config_generated.h"
BUILD_ID_PATH = ROOT / "build/Debug/generated/flight_build_id.h"
ELF_PATH = ROOT / "build/Debug/air_ctrl.elf"
FLASHED_ELF_PATH = ELF_PATH.with_name("air_ctrl.flashed.elf")
ABI = 22
TELEMETRY_ABI = 8
MAX_EXTRA_WAYPOINTS = 7
WAYPOINT_ACTIONS = {"next": 0, "land_stop": 1, "land_rearm": 2,
                    "hold": 3, "land_wait": 4, "fly_through": 5,
                    "fly_through_impact_skip": 6,
                    "fly_through_impact_hold": 7}
PORT = 8767
API_VERSION = 2
CAPABILITIES = {"mavlink_recording": True, "mavlink_flash": True, "sd_logs": True}
FIELDS = (
    ("target_x_m", "f", -30.0, 30.0),
    ("target_y_m", "f", -30.0, 30.0),
    ("target_up_m", "f", 0.0, 20.0),
    ("climb_rate_m_s", "f", 0.1, 20.0),
    ("horizontal_speed_m_s", "f", 0.1, 20.0),
    ("horizontal_accel_m_s2", "f", 0.1, 200.0),
    ("climb_accel_m_s2", "f", 0.1, 100.0),
    ("hover_ms", "I", 0, 600000),
    ("arm_wait_ms", "I", 500, 30000),
    ("arm_retry_ms", "I", 500, 10000),
    ("offboard_prestream_ms", "I", 1000, 10000),
    ("position_timeout_ms", "I", 200, 5000),
    ("heartbeat_timeout_ms", "I", 0, 10000),
    ("setpoint_period_ms", "I", 40, 200),
    ("mode_retry_ms", "I", 500, 10000),
    ("land_retry_ms", "I", 500, 10000),
    ("arrival_xy_m", "f", 0.05, 2.0),
    ("arrival_z_m", "f", 0.05, 2.0),
    ("horizontal_tracking_accel_m_s2", "f", 0.1, 200.0),
    ("horizontal_lead_m", "f", 0.1, 2.0),
    ("departure_speed_m_s", "f", 0.1, 20.0),
    ("departure_accel_m_s2", "f", 0.1, 30.0),
    ("impact_threshold_m_s2", "f", 15.0, 80.0),
    ("impact_max_retreat_m", "f", 0.0, 2.0),
    ("vision_pursuit_speed_m_s", "f", 0.0, 20.0),
    ("vision_follow_distance_m", "f", 0.0, 10.0),
    ("safety_tilt_limit_deg", "f", 5.0, 90.0),
    ("vision_climb_rate_m_s", "f", 0.1, 20.0),
    ("takeoff_accel_m_s2", "f", 0.1, 5.0),
    ("vision_height_tolerance_m", "f", 0.01, 0.5),
    ("vision_height_stable_speed_m_s", "f", 0.01, 1.0),
    ("vision_height_stable_ms", "I", 0, 10000),
    ("vision_height_align_speed_m_s", "f", 0.05, 2.0),
    ("vision_height_align_accel_m_s2", "f", 0.1, 5.0),
    ('cam_tx_m', 'f', -2, 2),
    ('cam_ty_m', 'f', -2, 2),
    ('cam_tz_m', 'f', -2, 2),
    ('cam_roll_deg', 'f', -180, 180),
    ('cam_pitch_deg', 'f', -180, 180),
    ('cam_yaw_deg', 'f', -180, 180),
    ('rf_tx_m', 'f', -2, 2),
    ('rf_ty_m', 'f', -2, 2),
    ('rf_tz_m', 'f', -2, 2),
    ('vis_time_mode', 'I', 0, 1),
    ('vis_latency_ms', 'f', 0, 300),
    ('hit_tx_m', 'f', -2, 2),
    ('hit_ty_m', 'f', -2, 2),
    ('hit_tz_m', 'f', -2, 2),
    ('vision_height_approach_speed_m_s', 'f', 0.05, 2),
    ('vision_height_approach_accel_m_s2', 'f', 0.1, 5),
    ('vision_height_gate_calibrated', 'I', 0, 1),
    ('vision_height_gate_half_m', 'f', 0.01, 1),
    ('vision_height_consist_frames', 'I', 3, 9),
    ('vision_height_consist_span_m', 'f', 0.01, 0.5),
    ('vision_height_pitch_rate_rad_s', 'f', 0.1, 5),
    ('vision_height_min_dist_m', 'f', 0.1, 10),
    ('vision_height_max_dist_m', 'f', 1, 100),
    ('vision_height_blind_lock_m', 'f', 0.1, 10),
    ('vision_height_loss_lock_ms', 'I', 50, 1000),
    ('vision_height_window_gap_ms', 'I', 50, 2000),
)
# Appended fields follow the action table in the C/SWD layout.
TAIL_FLOAT_FIELDS = ("impact_threshold_m_s2", "impact_max_retreat_m",
                     "vision_pursuit_speed_m_s", "vision_follow_distance_m",
                     "safety_tilt_limit_deg", "vision_climb_rate_m_s",
                     "takeoff_accel_m_s2", "vision_height_tolerance_m",
                     "vision_height_stable_speed_m_s")
TAIL_FIELDS = (*TAIL_FLOAT_FIELDS, "vision_height_stable_ms",
               "vision_height_align_speed_m_s", "vision_height_align_accel_m_s2",
               'cam_tx_m', 'cam_ty_m', 'cam_tz_m', 'cam_roll_deg', 'cam_pitch_deg', 'cam_yaw_deg', 'rf_tx_m', 'rf_ty_m', 'rf_tz_m', 'vis_time_mode', 'vis_latency_ms', 'hit_tx_m', 'hit_ty_m', 'hit_tz_m', 'vision_height_approach_speed_m_s', 'vision_height_approach_accel_m_s2', 'vision_height_gate_calibrated', 'vision_height_gate_half_m', 'vision_height_consist_frames', 'vision_height_consist_span_m', 'vision_height_pitch_rate_rad_s', 'vision_height_min_dist_m', 'vision_height_max_dist_m', 'vision_height_blind_lock_m', 'vision_height_loss_lock_ms', 'vision_height_window_gap_ms')
CONFIG_STRUCT = struct.Struct("<I7f9I6fI21f11I9fI2ffffffffffIffffffIfIfffffII")
TELEMETRY_STRUCT = struct.Struct("<30I12f52s4If5I")
SAFETY_STRUCT = struct.Struct("<7I4f")
SAFETY_HEIGHT_STRUCT = struct.Struct("<7I4f4I4f")
SAFETY_REASONS = (
    "正常", "估计状态无效或过期", "下视测距无效或过期",
    "测距与本地高度持续不一致", "测距变化与垂直速度方向矛盾",
    "测距高度超过任务上限（旧固件）", "姿态过期或倾角超过保护范围",
    "起飞确认超时", "等待地面静止和 STANDBY 状态",
    "等待飞控心跳和本地位置数据",
    "高度一致性确认中：已暂停推进，等待测距与本地高度恢复一致",
    "等待姿态补偿后的有效离地高度：已暂停推进",
)
TELEMETRY_NAMES = (
    "abi_version", "build_id", "now_ms", "config_applied_seq", "target_sysid", "armed",
    "offboard", "terminal", "landing", "heartbeat_age_ms", "position_age_ms",
    "arm_request_count", "last_arm_ack_result", "arm_ack_age_ms",
    "mode_request_count", "last_mode_ack_result", "mode_ack_age_ms", "rx_bytes",
    "rx_frames", "rx_heartbeats", "rx_positions", "rx_arm_acks", "rx_statuses",
    "last_rx_msgid", "uart_error_code", "estimator_flags", "estimator_age_ms",
    "rx_estimators", "waypoint_index", "waypoint_count", "x", "y", "z", "relative_x",
    "relative_y", "relative_up", "home_x", "home_y", "home_z",
    "setpoint_x", "setpoint_y", "setpoint_up", "last_status", "mission_phase",
    "landed_state", "ground_confirmed", "landed_state_age_ms",
    "imu_accel_m_s2", "imu_age_ms", "impact_skip_count",
    "impact_hold_active", "impact_hold_count", "impact_braking",
)
REQUIRED_SYMBOLS = (
    "g_flight_build_id", "g_flight_config_seq", "g_flight_config",
    "g_flight_telemetry_seq", "g_flight_telemetry", "g_flight_resume_request",
    "g_mavlog_state", "g_mavlog_buffer",
    "g_mavflash_state", "g_mavflash_request",
    "g_flight_safety", "g_flight_safety_seq",
)


def validate_config(value: object) -> dict:
    if not isinstance(value, dict) or set(value) != {f[0] for f in FIELDS} | {"extra_waypoints", "auto_arm", "takeoff_protection_enabled", "takeoff_confirmation_enabled", "waypoint_actions"}:
        raise ValueError("参数字段不完整或包含未知字段")
    if not isinstance(value["auto_arm"], bool):
        raise ValueError("首次自动解锁必须是开或关")
    if not isinstance(value["takeoff_protection_enabled"], bool):
        raise ValueError("横向偏离保护必须是开或关")
    if not isinstance(value["takeoff_confirmation_enabled"], bool):
        raise ValueError("离地确认保护必须是开或关")
    cleaned = {}
    for name, kind, minimum, maximum in FIELDS:
        item = value[name]
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise ValueError(f"{name} 必须是数字")
        if not math.isfinite(item) or not minimum <= item <= maximum:
            raise ValueError(f"{name} 范围应为 {minimum}–{maximum}")
        if kind == "I" and (not isinstance(item, int) or item != int(item)):
            raise ValueError(f"{name} 必须是整数")
        if name == "heartbeat_timeout_ms" and 0 < item < 500:
            raise ValueError("心跳超时应为 0（无限等待）或 500–10000 毫秒")
        cleaned[name] = float(item) if kind == "f" else int(item)
    if not (cleaned["vision_height_min_dist_m"] <= cleaned["vision_height_blind_lock_m"] < cleaned["vision_height_max_dist_m"]):
        raise ValueError("视觉距离需满足：最小距离 ≤ 锁定距离 < 最大距离")
    waypoints = value["extra_waypoints"]
    if not isinstance(waypoints, list) or len(waypoints) > MAX_EXTRA_WAYPOINTS:
        raise ValueError("后续航点最多 7 个")
    cleaned["extra_waypoints"] = []
    for index, waypoint in enumerate(waypoints, start=2):
        if not isinstance(waypoint, dict) or set(waypoint) != {"x_m", "y_m", "up_m"}:
            raise ValueError(f"航点 {index} 需要 X、Y、高度")
        point = {}
        for name, minimum, maximum in (("x_m", -30.0, 30.0),
                                       ("y_m", -30.0, 30.0),
                                       ("up_m", 0.0, 20.0)):
            number = waypoint[name]
            if isinstance(number, bool) or not isinstance(number, (int, float)) or not math.isfinite(number) or not minimum <= number <= maximum:
                raise ValueError(f"航点 {index} 的 {name} 超出范围 {minimum}–{maximum}")
            point[name] = float(number)
        cleaned["extra_waypoints"].append(point)
    actions = value["waypoint_actions"]
    if (not isinstance(actions, list) or len(actions) != len(waypoints) + 1 or
            any(action not in WAYPOINT_ACTIONS for action in actions)):
        raise ValueError("每个航点都需要一个有效的到达动作")
    if actions[-1] in ("land_rearm", "land_wait", "fly_through",
                       "fly_through_impact_skip", "fly_through_impact_hold"):
        raise ValueError("最后一个航点后没有下一航点，不能选择再解锁或直通")
    cleaned["auto_arm"] = value["auto_arm"]
    cleaned["takeoff_protection_enabled"] = value["takeoff_protection_enabled"]
    cleaned["takeoff_confirmation_enabled"] = value["takeoff_confirmation_enabled"]
    cleaned["waypoint_actions"] = list(actions)
    return cleaned


def config_bytes(config: dict) -> bytes:
    points = config["extra_waypoints"]
    values = [coordinate for point in points for coordinate in
              (point["x_m"], point["y_m"], point["up_m"])]
    values.extend([0.0] * (3 * (MAX_EXTRA_WAYPOINTS - len(points))))
    actions = [WAYPOINT_ACTIONS[action] for action in config["waypoint_actions"]]
    actions.extend([0] * (MAX_EXTRA_WAYPOINTS + 1 - len(actions)))
    return CONFIG_STRUCT.pack(ABI, *(config[name] for name, *_ in FIELDS[:-len(TAIL_FIELDS)]),
                              len(points), *values, int(config["auto_arm"]),
                              int(config["takeoff_protection_enabled"]),
                              int(config["takeoff_confirmation_enabled"]), *actions,
                              *(config[name] for name in TAIL_FIELDS))


def generated_header(config: dict) -> str:
    def float_literal(value: float) -> str:
        literal = f"{value:.8g}"
        return (literal if "." in literal or "e" in literal else literal + ".0") + "f"

    lines = [
        "/* Generated from web/config.json by web/server.py. */",
        "#ifndef FLIGHT_CONFIG_GENERATED_H",
        "#define FLIGHT_CONFIG_GENERATED_H",
        "#define FLIGHT_CONFIG_DEFAULTS { \\",
        "  .abi_version = FLIGHT_CONFIG_ABI, \\",
    ]
    for name, kind, *_ in FIELDS:
        if kind == "f":
            number = float_literal(config[name])
        else:
            number = f"{config[name]}u"
        lines.append(f"  .{name} = {number}, \\")
    lines.append(f"  .extra_count = {len(config['extra_waypoints'])}u, \\")
    for index, point in enumerate(config["extra_waypoints"]):
        lines.append(f"  .extra_waypoints[{index}] = {{ .x_m = {float_literal(point['x_m'])}, "
                     f".y_m = {float_literal(point['y_m'])}, .up_m = {float_literal(point['up_m'])} }}, \\")
    lines.append(f"  .auto_arm = {int(config['auto_arm'])}u, \\")
    lines.append(f"  .takeoff_protection_enabled = {int(config['takeoff_protection_enabled'])}u, \\")
    lines.append(f"  .takeoff_confirmation_enabled = {int(config['takeoff_confirmation_enabled'])}u, \\")
    for index, action in enumerate(config["waypoint_actions"]):
        lines.append(f"  .waypoint_actions[{index}] = {WAYPOINT_ACTIONS[action]}u, \\")
    lines[-1] = lines[-1].replace(", \\", " \\")
    lines += ["}", "#endif", ""]
    return "\n".join(lines)


def atomic_write(path: Path, content: str) -> None:
    temp = path.with_name(path.name + ".tmp")
    temp.write_text(content, encoding="utf-8")
    temp.replace(path)


def save_config(config: dict) -> None:
    config = validate_config(config)
    atomic_write(CONFIG_PATH, json.dumps(config, ensure_ascii=False, indent=2) + "\n")
    atomic_write(HEADER_PATH, generated_header(config))


def load_config() -> dict:
    value = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    value.setdefault("vision_follow_distance_m", 0.15)
    # Preserve the effective legacy cosine threshold, not its incorrect comment.
    value.setdefault("safety_tilt_limit_deg", 34.77)
    # Old files shared one vertical limit; inherit it without changing speed.
    value.setdefault("vision_climb_rate_m_s", value.get("climb_rate_m_s", 0.6))
    value.setdefault("takeoff_accel_m_s2", 0.5)
    value.setdefault("vision_height_tolerance_m", 0.05)
    value.setdefault("vision_height_stable_speed_m_s", 0.10)
    value.setdefault("vision_height_stable_ms", 300)
    value.setdefault("vision_height_align_speed_m_s", 0.3)
    value.setdefault("vision_height_align_accel_m_s2", 0.5)
    value.setdefault('cam_tx_m', 0)
    value.setdefault('cam_ty_m', 0)
    value.setdefault('cam_tz_m', 0.05)
    value.setdefault('cam_roll_deg', 0)
    value.setdefault('cam_pitch_deg', 0)
    value.setdefault('cam_yaw_deg', 0)
    value.setdefault('rf_tx_m', 0)
    value.setdefault('rf_ty_m', 0)
    value.setdefault('rf_tz_m', 0)
    value.setdefault('vis_time_mode', 0)
    value.setdefault('vis_latency_ms', 45)
    value.setdefault('hit_tx_m', 0)
    value.setdefault('hit_ty_m', 0)
    value.setdefault('hit_tz_m', 0)
    value.setdefault('vision_height_approach_speed_m_s', 0.3)
    value.setdefault('vision_height_approach_accel_m_s2', 0.5)
    value.setdefault('vision_height_gate_calibrated', 0)
    value.setdefault('vision_height_gate_half_m', 0.3)
    value.setdefault('vision_height_consist_frames', 3)
    value.setdefault('vision_height_consist_span_m', 0.1)
    value.setdefault('vision_height_pitch_rate_rad_s', 0.8)
    value.setdefault('vision_height_min_dist_m', 0.6)
    value.setdefault('vision_height_max_dist_m', 30)
    value.setdefault('vision_height_blind_lock_m', 0.7)
    value.setdefault('vision_height_loss_lock_ms', 200)
    value.setdefault('vision_height_window_gap_ms', 300)
    value.pop("takeoff_jerk_m_s3", None)
    value.pop("takeoff_height_lead_m", None)
    value.pop("vision_lateral_speed_m_s", None)  # Removed setting in saved configs.
    return validate_config(value)


def read_build_id() -> int:
    match = re.search(r"#define FLIGHT_BUILD_ID 0x([0-9A-Fa-f]{8})u",
                      BUILD_ID_PATH.read_text(encoding="ascii"))
    if not match:
        raise RuntimeError("找不到固件构建标识")
    return int(match.group(1), 16)


def in_firmware_ram(address: int, size: int = 4) -> bool:
    return any(start <= address and address + size <= end for start, end in (
        (0x20000000, 0x20020000),  # DTCM in earlier firmware
        (0x24000000, 0x24080000),  # AXI SRAM
    ))


def elf_symbols() -> dict[str, int]:
    return firmware_image(ELF_PATH)[0].copy()


def firmware_image(path):
    if not path.is_file():
        raise RuntimeError("请先构建 Debug 固件")
    stat = path.stat()
    return _inspect_firmware(path, stat.st_ino, stat.st_mtime_ns, stat.st_size)


@lru_cache(maxsize=4)
def _inspect_firmware(path, inode, modified, file_size):
    result = subprocess.run(
        ["arm-none-eabi-nm", "-an", str(path)],
        capture_output=True, text=True, timeout=5, check=True,
    )
    names = {}
    for line in result.stdout.splitlines():
        match = re.fullmatch(r"([0-9a-fA-F]+)\s+\w\s+(\S+)", line)
        if match and match.group(2) in REQUIRED_SYMBOLS + sd_logs.SYMBOLS + (sd_logs.HEALTH_SYMBOL, sd_logs.ACTIVITY_SYMBOL, sd_logs.INIT_DETAIL_SYMBOL, sd_logs.POWERON_SYMBOL):
            names[match.group(2)] = int(match.group(1), 16)
        elif match and match.group(2) == sd_logs.CLEAR_SYMBOL:
            address = int(match.group(1), 16)
            if 0x08000000 <= address < 0x08100000:
                names[sd_logs.CLEAR_SYMBOL] = address
    if not set(REQUIRED_SYMBOLS + sd_logs.SYMBOLS).issubset(names):
        raise RuntimeError("ELF 缺少网页调试符号，请重新构建并烧录")
    if any(not in_firmware_ram(addr) for name, addr in names.items() if name != sd_logs.CLEAR_SYMBOL):
        raise RuntimeError("调试符号地址不在 STM32 RAM 范围内")
    sections = subprocess.run(
        ["arm-none-eabi-objdump", "-h", str(path)],
        capture_output=True, text=True, timeout=5, check=True,
    ).stdout
    address = names["g_flight_build_id"]
    for line in sections.splitlines():
        match = re.match(r"\s*\d+\s+\.data\s+([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)", line)
        if match:
            size, vma, lma, file_offset = (int(value, 16) for value in match.groups())
            relative = address - vma
            if 0 <= relative <= size - 4 and 0x08000000 <= lma + relative <= 0x080ffffc:
                with path.open("rb") as image:
                    image.seek(file_offset + relative)
                    build_id, = struct.unpack("<I", image.read(4))
                stat = path.stat()
                if (stat.st_ino, stat.st_mtime_ns, stat.st_size) != (inode, modified, file_size):
                    raise RuntimeError("固件正在更新，请稍后刷新")
                return names, build_id, lma + relative
    raise RuntimeError("无法从 ELF 读取固件编号")


class OpenOCDTimeout(RuntimeError):
    """A Tcl command reached a socket but did not complete."""


class OpenOCD:
    """Fixed-address, fixed-command client for OpenOCD's loopback Tcl RPC."""

    def __init__(self, port: int | None = None):
        self.port = port

    def _ports(self) -> list[int]:
        if self.port is not None:
            return [self.port]
        return list(dict.fromkeys(port for _, port in project_openocd_sessions() if port))

    def command(self, expression: str) -> str:
        connection = None
        last_error = None
        for port in self._ports():
            try:
                connection = socket.create_connection(("127.0.0.1", port), timeout=1.0)
                break
            except OSError as exc:
                last_error = exc
        if connection is None:
            raise last_error or ConnectionRefusedError("OpenOCD Tcl 端口未监听")
        with connection as conn:
            conn.settimeout(4.0)
            chunks = []
            try:
                conn.sendall(expression.encode("ascii") + b"\x1a")
                while True:
                    part = conn.recv(4096)
                    if not part:
                        raise RuntimeError(f"OpenOCD Tcl 端口 {port} 已断开连接")
                    chunks.append(part)
                    if b"\x1a" in part:
                        break
            except TimeoutError as exc:
                operation = " ".join(expression.split()[:3])
                raise OpenOCDTimeout(f"OpenOCD Tcl 端口 {port} 未完成 {operation}，请查看 J-Link 任务终端。") from exc
            result = b"".join(chunks).split(b"\x1a", 1)[0].decode("ascii", "replace").strip()
            if "Error:" in result or "error:" in result:
                raise RuntimeError(result[:240])
            return result

    def read_words(self, addr: int, count: int) -> list[int]:
        result = self.command(f"stm32h7x.cpu0 mdw 0x{addr:08x} {count}")
        try:
            words = []
            for line in result.splitlines():
                _, separator, values = line.partition(":")
                if not separator:
                    raise ValueError("missing address")
                words.extend(int(word, 16) for word in values.split())
        except ValueError as exc:
            raise RuntimeError(f"OpenOCD 读取失败：{result[:120]}") from exc
        if len(words) != count:
            raise RuntimeError(f"OpenOCD 返回 {len(words)} 个字，预期 {count} 个")
        return words

    def write_words(self, addr: int, words: list[int]) -> None:
        # This OpenOCD build exposes target-specific mww. Use explicit
        # addresses and bundle the writes in one Tcl round-trip.
        pairs = " ".join(f"0x{addr + index * 4:08x} 0x{word:08x}"
                         for index, word in enumerate(words))
        result = self.command(
            f"foreach {{address value}} {{{pairs}}} {{stm32h7x.cpu0 mww $address $value}}"
        )
        if result:
            raise RuntimeError(f"OpenOCD 写入失败：{result[:120]}")



def decode_telemetry(raw: bytes) -> dict:
    unpacked = TELEMETRY_STRUCT.unpack(raw)
    telemetry = dict(zip(TELEMETRY_NAMES, unpacked))
    if telemetry["abi_version"] != TELEMETRY_ABI:
        raise RuntimeError("板上固件遥测版本不匹配，请烧录新固件")
    telemetry["last_status"] = telemetry["last_status"].split(b"\0", 1)[0].decode("utf-8", "replace")
    for name in ("armed", "offboard", "terminal", "landing", "ground_confirmed",
                 "impact_hold_active", "impact_braking"):
        telemetry[name] = bool(telemetry[name])
    for name in ("heartbeat_age_ms", "position_age_ms", "arm_ack_age_ms",
                 "mode_ack_age_ms", "estimator_age_ms", "landed_state_age_ms",
                 "imu_age_ms"):
        if telemetry[name] == 0xFFFFFFFF:
            telemetry[name] = None
    return telemetry


def friendly_error(exc: Exception) -> str:
    if isinstance(exc, ConnectionRefusedError):
        return "网页未找到 air_ctrl 的 OpenOCD 连接。请保持 VS Code 的“STM32: 连接 J-Link (读取日志，保持运行)”任务运行，或使用正在运行的 Cortex-Debug 会话。"
    if isinstance(exc, (TimeoutError, socket.timeout)):
        return "连接 OpenOCD Tcl 端口超时，请检查 J-Link 任务或调试会话是否仍在运行。"
    return str(exc)


class Bridge:
    def __init__(self, openocd: OpenOCD | None = None):
        self.openocd = openocd or OpenOCD()
        self.lock = threading.RLock()
        self.last_seq = None
        self.last_progress = 0.0
        self.expected_config_seq = None

    def _read_snapshot(self, symbols: dict, key: str, size: int) -> tuple[int, bytes]:
        seq_addr = symbols[key + "_seq"]
        data_addr = symbols[key]
        for _ in range(3):
            before = self.openocd.read_words(seq_addr, 1)[0]
            if before & 1:
                continue
            words = self.openocd.read_words(data_addr, size // 4)
            after = self.openocd.read_words(seq_addr, 1)[0]
            if before == after:
                return before, struct.pack("<" + "I" * len(words), *words)
        raise RuntimeError("STM32 正在更新数据，请稍后重试")

    def _matched_firmware(self):
        runtime_mismatch = None
        mismatches = []
        errors = []
        for path in (ELF_PATH, FLASHED_ELF_PATH):
            if path == FLASHED_ELF_PATH and not path.is_file():
                continue
            try:
                symbols, expected, flash_address = firmware_image(path)
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                errors.append(exc)
                continue
            flash_id = self.openocd.read_words(flash_address, 1)[0]
            if flash_id != expected:
                mismatches.append(f"Flash 0x{flash_address:08X} 读到 0x{flash_id:08X}，ELF 期望 0x{expected:08X}")
                continue
            actual = self.openocd.read_words(symbols["g_flight_build_id"], 1)[0]
            if actual == expected:
                return symbols.copy(), expected
            runtime_mismatch = (symbols["g_flight_build_id"], actual, expected)
        if runtime_mismatch is not None:
            address, actual, expected = runtime_mismatch
            diagnostic = ""
            try:
                icsr, vtor = self.openocd.read_words(0xE000ED04, 2)
                cfsr, hfsr = self.openocd.read_words(0xE000ED28, 2)
                dhcsr = self.openocd.read_words(0xE000EDF0, 1)[0]
                diagnostic = (f" CPU{'暂停' if dhcsr & (1 << 17) else '未暂停'}，"
                              f"向量表 0x{vtor:08X}，异常号 {icsr & 0x1ff}，"
                              f"CFSR 0x{cfsr:08X}，HFSR 0x{hfsr:08X}。")
            except (OSError, RuntimeError):
                pass
            raise RuntimeError(
                f"Flash 固件已匹配，但 RAM 0x{address:08X} 读到 0x{actual:08X}，期望 0x{expected:08X}。"
                + diagnostic
            )
        if not mismatches:
            raise errors[0]
        raise RuntimeError(
            f"固件编号不匹配（{mismatches[0]}）。"
            "请运行“STM32: 烧录 J-Link (烧录后自动运行)”，确认校验通过后重新连接。"
        )

    def _matched_symbols(self) -> dict:
        return self._matched_firmware()[0]

    def _require_config_abi(self, symbols: dict) -> None:
        # Require the same parameter layout before reading or writing it,
        # including a build matched through air_ctrl.flashed.elf.
        if self.openocd.read_words(symbols["g_flight_config"], 1)[0] != ABI:
            raise RuntimeError("板上固件参数版本不匹配，请烧录新固件后再保存并应用")

    def state(self) -> dict:
        with self.lock:
            config = load_config()
            response = {"config": config, "link_connected": False, "connected": False, "running": False,
                        "telemetry": None, "applied": False, "reason": ""}
            try:
                cpuid = self.openocd.read_words(0xE000ED00, 1)[0]
                if (cpuid >> 4) & 0xfff != 0xc27:
                    raise RuntimeError(f"OpenOCD 未读到 Cortex-M7 的 CPUID（0x{cpuid:08X}），请检查 J-Link 的 SWD 连接和板子供电。")
                response["link_connected"] = True
                symbols = self._matched_symbols()
                seq, raw = self._read_snapshot(symbols, "g_flight_telemetry", TELEMETRY_STRUCT.size)
                telemetry = decode_telemetry(raw)
                self._require_config_abi(symbols)
                config_seq, ram_config = self._read_snapshot(symbols, "g_flight_config", CONFIG_STRUCT.size)
                now = time.monotonic()
                if self.last_seq is not None and seq != self.last_seq:
                    self.last_seq = seq
                    self.last_progress = now
                elif self.last_seq is None:
                    self.last_seq = seq
                response["connected"] = True
                response["running"] = now - self.last_progress < 1.5
                response["telemetry"] = telemetry
                response["safety"] = self._safety_status(symbols)
                response["flash_recording"] = self._flash_status(symbols)
                response["applied"] = (response["running"] and
                                       telemetry["config_applied_seq"] == config_seq and
                                       ram_config == config_bytes(config))
                if not response["running"]:
                    response["reason"] = ("调试链路已连接，等待下一次遥测更新" if self.last_progress == 0.0
                                          else "调试链路已连接，但遥测未更新，请检查 MCU 是否暂停或启动异常")
                elif not response["applied"]:
                    response["reason"] = "网页配置尚未在运行固件生效，请保存并应用"
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                response["reason"] = friendly_error(exc)
            return response

    def _capture_state(self, symbols: dict, build_id: int) -> dict:
        words = self.openocd.read_words(symbols["g_mavlog_state"], mavlink_recording.STATE.size // 4)
        # Read reservation AFTER commit. A running producer can advance across
        # the block read; an older reservation must not invalidate a newer commit.
        words[4] = self.openocd.read_words(symbols["g_mavlog_state"] + 16, 1)[0]
        return mavlink_recording.unpack_state(struct.pack("<11I", *words), build_id)

    def capture_begin(self) -> tuple[dict, dict]:
        with self.lock:
            symbols, build_id = self._matched_firmware()
            if not in_firmware_ram(symbols["g_mavlog_buffer"], mavlink_recording.CAPACITY):
                raise RuntimeError("日志缓冲地址超出 STM32 SRAM 范围")
            return symbols, self._capture_state(symbols, build_id)

    def capture_read(self, symbols: dict, build_id: int, cursor: int) -> dict:
        with self.lock:
            before = self._capture_state(symbols, build_id)
            end = before["committed"]
            if cursor > end:
                raise RuntimeError("板上日志计数回退，STM32 可能已重启")
            start = max(cursor, end - mavlink_recording.CAPACITY)
            lost = start - cursor
            size = min(end - start, mavlink_recording.MAX_READ)
            data = bytearray()
            position = start % mavlink_recording.CAPACITY
            for offset, length in ((position, min(size, mavlink_recording.CAPACITY - position)),
                                   (0, max(0, size - (mavlink_recording.CAPACITY - position)))):
                if length:
                    words = self.openocd.read_words(symbols["g_mavlog_buffer"] + offset, length // 4)
                    data.extend(struct.pack("<" + "I" * len(words), *words))
            after = self._capture_state(symbols, build_id)
            if after["committed"] < end or after["rx_bytes"] < before["rx_bytes"]:
                raise RuntimeError("读取过程中 STM32 已重启，本段记录停止")
            # A pending writer may overwrite bytes before it publishes commit.
            if after["reserved"] - start > mavlink_recording.CAPACITY:
                return {"state": after, "cursor": after["committed"], "data": b"",
                        "lost": after["committed"] - cursor}
            return {"state": after, "cursor": start + size, "data": bytes(data), "lost": lost}

    def capture_telemetry(self, symbols: dict) -> dict:
        with self.lock:
            _, raw = self._read_snapshot(symbols, "g_flight_telemetry", TELEMETRY_STRUCT.size)
            telemetry = decode_telemetry(raw)
            telemetry["safety"] = self._safety_status(symbols)
            return telemetry

    def _safety_status(self, symbols: dict) -> dict:
        _, raw = self._read_snapshot(symbols, "g_flight_safety", SAFETY_STRUCT.size)
        values = SAFETY_STRUCT.unpack(raw)
        safety = dict(zip(("version", "fault", "fault_ms", "waiting", "range_age_ms",
                           "attitude_age_ms", "land_requests", "measured_up",
                           "height_error", "roll", "pitch"), values))
        if safety["version"] >= 2:
            _, raw = self._read_snapshot(symbols, "g_flight_safety", SAFETY_HEIGHT_STRUCT.size)
            extended = SAFETY_HEIGHT_STRUCT.unpack(raw)
            safety.update(zip(("height_ready", "height_status", "height_age_ms", "height_frame",
                               "height_agl", "height_vup", "target_height_agl", "px4_relative_up"), extended[11:]))
        code = safety["fault"] or safety["waiting"]
        safety["message"] = SAFETY_REASONS[code] if code < len(SAFETY_REASONS) else "未知保护状态"
        return safety

    def _flash_status(self, symbols: dict) -> dict:
        words = self.openocd.read_words(symbols["g_mavflash_state"], mavlink_flash.STATE.size // 4)
        state = mavlink_flash.decode_state(struct.pack("<14I", *words))
        if not state["available"]:
            # Existing logs can be downloaded while halted at main(), before
            # the new boot initializes the writer. Never start the MCU to read.
            try:
                header = self._read_flash_words(0, 10)
                saved = mavlink_flash.parse_header(header)
                return {**saved, "available": True, "read_only": True, "phase": 3,
                        "active": False, "capacity": mavlink_flash.SIZE, "record_bytes": None,
                        "write_offset": 40, "lost_bytes": None,
                        "message": "已找到断电保留的日志，可直接下载"}
            except ValueError:
                return state
        return state

    def flash_command(self, command: str) -> dict:
        with self.lock:
            state = self.state()
            flash = state.get("flash_recording", {})
            telemetry = state.get("telemetry")
            if not (state["connected"] and state["running"] and
                    flash.get("available") and not flash.get("read_only")):
                raise ValueError("请烧录新固件并让 STM32 继续运行后操作板内记录")
            if command == "start":
                if flash.get("active"):
                    raise ValueError("板内记录尚未结束，请先停止并下载旧日志")
                if not (state["applied"] and telemetry and not telemetry["armed"] and
                        not state["config"]["auto_arm"] and telemetry["heartbeat_age_ms"] is not None and
                        telemetry["heartbeat_age_ms"] <= 1000):
                    raise ValueError("清空日志前须关闭首次自动解锁并应用，确认飞控未解锁且心跳正常")
            elif command != "stop":
                raise ValueError("板内记录指令无效")
            symbols = self._matched_symbols()
            previous = self.openocd.read_words(symbols["g_mavflash_request"], 1)[0]
            if previous != flash["request_ack"]:
                raise ValueError("上一条板内记录指令仍在处理，请稍后重试")
            request = ((previous + 0x100) & 0xFFFFFF00) | (1 if command == "start" else 2)
            self.openocd.write_words(symbols["g_mavflash_request"], [request])
            if self.openocd.read_words(symbols["g_mavflash_request"], 1)[0] != request:
                raise RuntimeError("板内记录指令读回失败")
            return {"request": request, "message": "已提交板内记录指令，等待 STM32 确认"}

    def flash_image(self) -> tuple[bytes, dict]:
        with self.lock:
            symbols = self._matched_symbols()
            state = self._flash_status(symbols)
            if not state.get("available") or state.get("active"):
                raise ValueError("请先停止板内记录，等待保存完成后下载")
            if not state.get("read_only"):
                pending = self.openocd.read_words(symbols["g_mavflash_request"], 1)[0]
                if pending != state["request_ack"]:
                    raise ValueError("板内指令尚未完成，请稍后下载")
            data = bytearray()
            for offset in range(0, mavlink_flash.SIZE, 1024):
                data.extend(self._read_flash_words(offset, 256))
            return bytes(data), state

    def _read_flash_words(self, offset: int, count: int) -> bytes:
        # H743 stores each logical 32-bit log word in a 32-byte flash word.
        stride = mavlink_flash.WORD_STRIDE // 4
        address = mavlink_flash.BASE + offset * stride
        words = self.openocd.read_words(address, count * stride)
        return struct.pack(f"<{count}I", *words[::stride])

    def apply(self, config: dict) -> tuple[bool, str]:
        with self.lock:
            symbols = self._matched_symbols()
            self._require_config_abi(symbols)
            addr = symbols["g_flight_config_seq"]
            previous = self.openocd.read_words(addr, 1)[0]
            if previous & 1:
                raise RuntimeError("上次写入未完成，请重启固件后重试")
            next_seq = (previous + 2) & 0xFFFFFFFF
            words = list(struct.unpack(f"<{CONFIG_STRUCT.size // 4}I", config_bytes(config)))
            self.openocd.write_words(addr, [(previous + 1) & 0xFFFFFFFF])
            try:
                if self.openocd.read_words(addr, 1)[0] != (previous + 1) & 0xFFFFFFFF:
                    raise RuntimeError("STM32 配置写入标记校验失败")
                self.openocd.write_words(symbols["g_flight_config"], words)
                if self.openocd.read_words(symbols["g_flight_config"], len(words)) != words:
                    raise RuntimeError("STM32 参数读回校验失败，固件将忽略这次更新")
                self.openocd.write_words(addr, [next_seq])
                if self.openocd.read_words(addr, 1)[0] != next_seq:
                    raise RuntimeError("STM32 配置提交校验失败")
            except Exception:
                # Leave odd: firmware will reject an incomplete configuration.
                raise
            self.expected_config_seq = next_seq
            return True, "已写入 STM32 RAM，等待运行中的固件确认"

    def resume(self) -> str:
        with self.lock:
            state = self.state()
            telemetry = state["telemetry"]
            if not (state["connected"] and state["running"] and
                    state["applied"] and telemetry is not None and
                    telemetry["mission_phase"] == 3 and
                    not telemetry["armed"] and not telemetry["terminal"] and
                    telemetry["waypoint_index"] + 1 < telemetry["waypoint_count"] and
                    telemetry["landed_state"] == 1 and
                    telemetry["ground_confirmed"] and
                    telemetry["landed_state_age_ms"] is not None and
                    telemetry["landed_state_age_ms"] <= 1500 and
                    telemetry["heartbeat_age_ms"] is not None and
                    (state["config"]["heartbeat_timeout_ms"] == 0 or
                     telemetry["heartbeat_age_ms"] <= state["config"]["heartbeat_timeout_ms"]) and
                    telemetry["position_age_ms"] is not None and
                    telemetry["position_age_ms"] <= state["config"]["position_timeout_ms"]):
                raise ValueError("仅在板上参数已生效、确认上锁并等待继续指令时才能继续任务")
            symbols = self._matched_symbols()
            addr = symbols["g_flight_resume_request"]
            next_seq = (self.openocd.read_words(addr, 1)[0] + 1) & 0xFFFFFFFF
            self.openocd.write_words(addr, [next_seq])
            if self.openocd.read_words(addr, 1)[0] != next_seq:
                raise RuntimeError("继续指令读回校验失败")
            return "继续指令已送到 STM32；等待飞控通过正常预检后解锁并前往下一航点"


BRIDGE = Bridge()
SD_LOGS = sd_logs.Logs(BRIDGE)
RECORDER = mavlink_recording.Recorder(BRIDGE, ROOT / "logs/mavlink", load_config)
CSRF_TOKEN = secrets.token_urlsafe(32)
SAVE_LOCK = threading.Lock()
BUILD_LOCK = threading.Lock()


class Handler(BaseHTTPRequestHandler):
    server_version = "FlightLocal/1.0"

    def log_request(self, code: int | str = "-", size: int | str = "-") -> None:
        if isinstance(code, int) and code >= 400:
            super().log_request(code, size)

    def _json(self, status: int, data: dict) -> None:
        payload = json.dumps(data, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(payload)

    def _host_ok(self) -> bool:
        return self.headers.get("Host") in (f"127.0.0.1:{PORT}", f"localhost:{PORT}")

    def _mutation_ok(self) -> bool:
        origin = self.headers.get("Origin", "")
        return (self.headers.get("X-Flight-Token") == CSRF_TOKEN and
                origin in (f"http://127.0.0.1:{PORT}", f"http://localhost:{PORT}"))

    def do_GET(self) -> None:
        if not self._host_ok():
            self._json(HTTPStatus.FORBIDDEN, {"error": "本地访问地址无效"})
            return
        route = urlsplit(self.path).path
        if route == "/api/bootstrap":
            self._json(HTTPStatus.OK, {"token": CSRF_TOKEN, "api_version": API_VERSION,
                                       "capabilities": CAPABILITIES})
        elif route == "/api/code-tree":
            try:
                self._json(HTTPStatus.OK, build_catalog(ROOT / "user_jhh"))
            except (OSError, ValueError) as exc:
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"error": str(exc)})
        elif route == "/api/state":
            self._json(HTTPStatus.OK, {**BRIDGE.state(), "recording": RECORDER.status(),
                                       "api_version": API_VERSION, "capabilities": CAPABILITIES})
        elif route == "/api/sd-logs":
            try:
                query = parse_qs(urlsplit(self.path).query)
                offset = int(query.get("offset", ["0"])[0])
                self._json(HTTPStatus.OK, SD_LOGS.list(offset))
            except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": friendly_error(exc)})
        elif route == "/api/sd-logs/size":
            name = parse_qs(urlsplit(self.path).query).get("name", [""])[0]
            try:
                self._json(HTTPStatus.OK, {"size": SD_LOGS.size(name)})
            except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": friendly_error(exc)})
        elif route == "/api/sd-logs/download":
            name = parse_qs(urlsplit(self.path).query).get("name", [""])[0]
            with tempfile.TemporaryFile() as output:
                try:
                    size = SD_LOGS.download(name, output)
                except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                    self._json(HTTPStatus.CONFLICT, {"error": friendly_error(exc)})
                    return
                output.seek(0)
                self.send_response(HTTPStatus.OK)
                content_type = "text/csv; charset=utf-8" if name.endswith(".CSV") else "application/octet-stream"
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Disposition", f'attachment; filename="{name}"')
                self.send_header("Content-Length", str(size))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                shutil.copyfileobj(output, self.wfile)
        elif route == "/api/mavlink-recording/status":
            self._json(HTTPStatus.OK, RECORDER.status())
        elif route in ("/api/mavlink-recording/download", "/api/mavlink-flash/download"):
            try:
                if route == "/api/mavlink-flash/download":
                    if RECORDER.status()["phase"] in ("recording", "stopping", "finalizing"):
                        raise ValueError("请先停止电脑实时记录，再导出板内日志")
                    image, flash_state = BRIDGE.flash_image()
                    path = mavlink_flash.export(image, ROOT / "logs/mavlink_flash", flash_state)
                else:
                    path = RECORDER.download()
            except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": str(exc)})
                return
            with path.open("rb") as source:
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
                self.send_header("Content-Length", str(path.stat().st_size))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                shutil.copyfileobj(source, self.wfile)
        elif route in ("/code", "/code/"):
            self._static("code.html", "text/html; charset=utf-8")
        elif route in ("/code.css", "/code.js"):
            self._static(route[1:], "text/css; charset=utf-8" if route.endswith(".css") else "text/javascript; charset=utf-8")
        elif route == "/logs":
            self._static("logs.html", "text/html; charset=utf-8")
        elif route in ("/logs.css", "/logs.js"):
            self._static(route[1:], "text/css; charset=utf-8" if route.endswith(".css") else "text/javascript; charset=utf-8")
        elif route in ("/", "/settings", "/telemetry", "/debug", "/constraints", "/logic"):
            self._static("index.html", "text/html; charset=utf-8")
        elif route in ("/app.js", "/style.css", "/code-analysis.html"):
            self._static("../analysis/code_trees/index.html" if route == "/code-analysis.html" else route[1:], "text/html; charset=utf-8" if route == "/code-analysis.html" else "text/javascript; charset=utf-8" if route.endswith(".js") else "text/css; charset=utf-8")
        elif route in ("/favicon.svg", "/favicon.ico"):
            self._static("favicon.svg", "image/svg+xml")
        else:
            self._json(HTTPStatus.NOT_FOUND, {"error": "页面不存在"})

    def _static(self, filename: str, content_type: str) -> None:
        payload = (WEB / filename).read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", self._analysis_csp(payload) if filename == "../analysis/code_trees/index.html" else "default-src 'self'; style-src 'self'; script-src 'self'; connect-src 'self'; img-src 'self' data:; base-uri 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(payload)

    def do_POST(self) -> None:
        if not self._host_ok() or not self._mutation_ok():
            self._json(HTTPStatus.FORBIDDEN, {"error": "本地令牌或来源验证失败"})
            return
        length = int(self.headers.get("Content-Length", "0"))
        if length < 0 or length > 8192:
            self._json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {"error": "请求过大"})
            return
        route = urlsplit(self.path).path
        if route == "/api/config":
            try:
                config = validate_config(json.loads(self.rfile.read(length)))
                with SAVE_LOCK:
                    save_config(config)
                    try:
                        applied, message = BRIDGE.apply(config)
                    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                        applied, message = False, friendly_error(exc)
                self._json(HTTPStatus.OK, {"saved": True, "written_to_ram": applied,
                                           "message": message})
            except (ValueError, json.JSONDecodeError) as exc:
                self._json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            except OSError as exc:
                self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})
        elif route == "/api/sd-logs/clear":
            try:
                confirmation = json.loads(self.rfile.read(length))
            except (ValueError, UnicodeError):
                confirmation = None
            if confirmation != {"confirm": "clear-sd-logs"}:
                self._json(HTTPStatus.BAD_REQUEST, {"error": "缺少清除日志确认"})
                return
            try:
                self._json(HTTPStatus.OK, SD_LOGS.clear())
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": friendly_error(exc)})
        elif route == "/api/sd-logs/time":
            self.rfile.read(length)
            try:
                self._json(HTTPStatus.OK, SD_LOGS.set_time())
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": str(exc)})
        elif route in ("/api/mavlink-flash/start", "/api/mavlink-flash/stop"):
            self.rfile.read(length)
            try:
                self._json(HTTPStatus.OK, BRIDGE.flash_command(route.rsplit("/", 1)[-1]))
            except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": friendly_error(exc)})
        elif route in ("/api/mavlink-recording/start", "/api/mavlink-recording/stop"):
            try:
                body = self.rfile.read(length)
                if route.endswith("/start"):
                    options = json.loads(body or b"{}")
                    if not isinstance(options, dict) or set(options) - {"duration_s"}:
                        raise ValueError("记录参数无效")
                    result = RECORDER.start(options.get("duration_s", 60))
                else:
                    result = RECORDER.stop()
                self._json(HTTPStatus.OK, result)
            except ValueError as exc:
                self._json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.CONFLICT, {"error": friendly_error(exc)})
        elif route == "/api/build":
            self.rfile.read(length)
            if not BUILD_LOCK.acquire(blocking=False):
                self._json(HTTPStatus.CONFLICT, {"error": "已有构建任务在进行"})
                return
            try:
                result = subprocess.run(["cmake", "--build", "--preset", "Debug"],
                                        cwd=ROOT, capture_output=True, text=True,
                                        timeout=120)
                self._json(HTTPStatus.OK if result.returncode == 0 else HTTPStatus.INTERNAL_SERVER_ERROR,
                           {"ok": result.returncode == 0,
                            "output": (result.stdout + result.stderr)[-12000:]})
            except (OSError, subprocess.TimeoutExpired) as exc:
                self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})
            finally:
                BUILD_LOCK.release()
        elif route == "/api/resume":
            self.rfile.read(length)
            try:
                self._json(HTTPStatus.OK, {"message": BRIDGE.resume()})
            except ValueError as exc:
                self._json(HTTPStatus.CONFLICT, {"error": str(exc)})
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"error": friendly_error(exc)})
        else:
            self._json(HTTPStatus.NOT_FOUND, {"error": "接口不存在"})

    @staticmethod
    def _analysis_csp(payload: bytes) -> str:
        """Allow only this snapshot's inline assets in the same-origin report frame."""
        import base64
        import hashlib
        document = payload.decode("utf-8")
        def hashes(tag: str) -> str:
            blocks = re.findall(r"<" + tag + r"\b[^>]*>([\s\S]*?)</" + tag + r">", document)
            return " ".join("'sha256-" + base64.b64encode(
                hashlib.sha256(block.encode("utf-8")).digest()).decode("ascii") + "'"
                for block in blocks)
        return ("default-src 'none'; style-src " + hashes("style") +
                "; script-src " + hashes("script") +
                "; base-uri 'none'; form-action 'none'; frame-ancestors 'self'")


def main() -> None:
    try:
        httpd = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    except OSError as exc:
        if exc.errno == errno.EADDRINUSE:
            raise SystemExit(f"air_ctrl / STM32H743 无法启动，网页端口 {PORT} 已被占用。") from None
        raise
    with httpd:
        print(f"air_ctrl / STM32H743: http://127.0.0.1:{PORT}", flush=True)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
