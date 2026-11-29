"""Persistent STM32H743VI log format; readable after MCU power cycles."""
from datetime import datetime
from pathlib import Path
import secrets
import struct
import zlib
from zoneinfo import ZoneInfo

if __package__:
    from . import mavlink_recording as recording
else:
    import mavlink_recording as recording

BASE = 0x08100000
WORD_STRIDE = 32
SIZE = 128 * 1024
MAGIC = 0x314C464D
BLOCK_MAGIC = 0x31424C46
COMMIT = 0xA55A3CC3
STATE = struct.Struct("<14I")
PHASES = {0: "尚未初始化", 1: "日志区为空", 2: "板内记录中", 3: "已保留日志",
          4: "空间已满，停止记录", 5: "写入已停止：错误", 6: "清空日志区中",
          7: "尚未找到有效板内日志，需先初始化日志区", 8: "初始化板内日志", 9: "正在保存结尾"}
ACTIVE = {2, 6, 8, 9}


def decode_state(raw: bytes) -> dict:
    names = ("magic", "abi", "phase", "write_offset", "record_bytes", "source_cursor",
             "lost_bytes", "blocks", "log_build_id", "start_ms", "request_ack",
             "command_result", "max_program_ticks", "tail_incomplete")
    state = dict(zip(names, STATE.unpack(raw)))
    if state["magic"] != MAGIC or state["abi"] != 1 or state["phase"] not in PHASES:
        return {"available": False, "message": "板内记录模块尚未初始化，请烧录新固件并继续运行"}
    if not 0 <= state["write_offset"] <= SIZE:
        raise RuntimeError("板内日志范围无效")
    return {**state, "available": True, "capacity": SIZE,
            "active": state["phase"] in ACTIVE, "message": PHASES[state["phase"]]}


def parse_header(image: bytes) -> dict:
    if len(image) < 40:
        raise ValueError("板内日志头不完整")
    fields = struct.unpack_from("<10I", image)
    if (fields[:4] != (MAGIC, 1, 40, SIZE) or fields[9] != COMMIT or
            fields[8] != zlib.crc32(image[:32])):
        raise ValueError("板内没有可读取的有效日志，请先清空并开始一次板内记录")
    return {"log_build_id": fields[4], "start_ms": fields[5], "initial_cursor": fields[6]}


def export(image: bytes, directory: Path, state: dict | None = None) -> Path:
    header = parse_header(image)
    if len(image) != SIZE:
        raise ValueError("Flash 导出长度不完整")
    stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
    folder = directory / f"mavlink_flash_{stamp}_{secrets.token_hex(3)}"
    folder.mkdir(parents=True)
    manifest = {"format": "stm32-internal-flash-v1", **header,
                "exported_at": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(),
                "capture_wall_time_unknown": True, "reader_state": state,
                "note": "MCU无文件系统和有效墙上时钟；原始记录保存在专用Flash分区，导出时生成文件"}
    files = recording.CaptureFiles(folder, manifest)
    (folder / "internal_flash.bin").write_bytes(image)
    offset, expected = 40, header["initial_cursor"]
    clean_end = False
    tail_error = None
    try:
        while offset + 20 <= SIZE:
            marker, length, cursor, checksum = struct.unpack_from("<4I", image, offset)
            if marker == 0xFFFFFFFF:
                break
            if (marker != BLOCK_MAGIC or length > 256 or length % 4 or
                    offset + length + 20 > SIZE or cursor < expected):
                tail_error = "末尾块不完整或范围无效"
                break
            payload = image[offset + 16:offset + 16 + length]
            commit = struct.unpack_from("<I", image, offset + 16 + length)[0]
            if commit != COMMIT or zlib.crc32(payload) != checksum:
                tail_error = "末尾块未提交或CRC不匹配"
                break
            if cursor > expected:
                files.gap(cursor - expected, "板内 Flash 写入未跟上 RAM 环形缓冲")
            files.feed(payload)
            expected = cursor + length
            offset += 20 + length
            if not length:
                clean_end = True
                break
        if tail_error:
            files.event("flash_incomplete_tail", message=tail_error)
        files.manifest.update(clean_end_marker=clean_end, flash_bytes_verified=offset)
        error = tail_error or (None if clean_end else "没有结束标记：可能直接断电或空间写满，已保留有效块")
        return files.close("internal_flash_export", error, state)
    except Exception:
        for file in files.files.values():
            file.close()
        raise
