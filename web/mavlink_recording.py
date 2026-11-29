"""Read STM32's diagnostic ring without halting it; export one reviewable ZIP.

Uses Python's standard library. common.xml metadata is bundled separately.
The raw stream is retained even for messages the firmware does not understand.
"""
from __future__ import annotations

from collections import Counter
from datetime import datetime
import csv
import json
import math
from pathlib import Path
import secrets
import struct
import threading
import time
import zipfile
from zoneinfo import ZoneInfo

STATE = struct.Struct("<11I")
RECORD = struct.Struct("<IHHII")
MAGIC = 0x31474C4D
RECORD_MAGIC = 0x3152564D
CAPACITY = 65536
MAX_READ = 16384
METADATA = json.loads(Path(__file__).with_name("mavlink_common.json").read_text())["messages"]
BASE_LENGTHS = {int(msgid): meta["min_size"] for msgid, meta in METADATA.items()}
TYPE_FORMATS = {"uint8_t": "B", "uint8_t_mavlink_version": "B",
                "int8_t": "b", "uint16_t": "H", "int16_t": "h",
                "uint32_t": "I", "int32_t": "i", "uint64_t": "Q",
                "int64_t": "q", "float": "f", "double": "d", "char": "s"}


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return "NaN" if math.isnan(value) else "Infinity" if value > 0 else "-Infinity"
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


def json_line(value) -> str:
    return json.dumps(json_safe(value), ensure_ascii=False, allow_nan=False) + "\n"


def decode_payload(msgid: int, payload: bytes) -> dict:
    meta = METADATA.get(str(msgid))
    if meta is None:
        return {}
    # Restore MAVLink 2 omitted trailing zeros, including extension fields.
    data = payload.ljust(meta["size"], b"\0")
    result = {}
    offset = 0
    for name, kind, count in meta["fields"]:
        fmt = "<" + (str(count or 1) if count or kind == "char" else "") + TYPE_FORMATS[kind]
        values = struct.unpack_from(fmt, data, offset)
        offset += struct.calcsize(fmt)
        if kind == "char":
            value = values[0].split(b"\0", 1)[0].decode("utf-8", "replace")
        else:
            value = list(values) if count else values[0]
        result[name] = value
    return json_safe(result)


def crc_x25(data: bytes, extra: int) -> int:
    crc = 0xFFFF
    for byte in (*data, extra):
        tmp = byte ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def unpack_state(raw: bytes, build_id: int) -> dict:
    names = ("magic", "abi", "capacity", "build_id", "reserved", "committed",
             "rx_bytes", "parsed_frames", "rx_gaps", "now_ms", "exhausted")
    state = dict(zip(names, STATE.unpack(raw)))
    if (state["magic"] != MAGIC or state["abi"] != 1 or
            state["capacity"] != CAPACITY or state["build_id"] != build_id):
        raise RuntimeError("板上记录模块未就绪或版本不匹配，请烧录新 Debug 固件并继续运行")
    if (state["committed"] % 4 or state["reserved"] % 4 or
            state["reserved"] < state["committed"]):
        raise RuntimeError("板上记录状态不一致，请重新读取")
    if state["exhausted"]:
        raise RuntimeError("板上诊断计数已用尽，当前日志已停止增长；重新启动固件后再记录")
    return state


class WireDecoder:
    """Independent MAVLink 1/2 framing and CRC; offsets refer to MCU RX bytes."""

    def __init__(self):
        self.buffer = bytearray()
        self.start = None
        self.counts = Counter()

    def reset(self):
        self.buffer.clear()
        self.start = None

    def feed(self, data: bytes, start: int, now_ms: int) -> list[dict]:
        if self.start is None or self.start + len(self.buffer) != start:
            self.reset()
            self.start = start
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            if self.buffer[0] not in (0xFE, 0xFD):
                del self.buffer[0]
                self.start += 1
                self.counts["unframed_bytes"] += 1
                continue
            v2 = self.buffer[0] == 0xFD
            header_size = 10 if v2 else 6
            if len(self.buffer) < header_size:
                break
            length = self.buffer[1]
            signed = v2 and bool(self.buffer[2] & 1)
            size = header_size + length + 2 + (13 if signed else 0)
            if len(self.buffer) < size:
                break
            raw = bytes(self.buffer[:size])
            msgid = int.from_bytes(raw[7:10], "little") if v2 else raw[5]
            meta = METADATA.get(str(msgid))
            checksum = int.from_bytes(raw[header_size + length:header_size + length + 2], "little")
            crc_ok = (crc_x25(raw[1:header_size + length], meta["crc_extra"]) == checksum
                      if meta else None)
            if crc_ok is False:
                self.counts["crc_fail_candidates"] += 1
                # Do not trust length after corruption: search again one byte later.
                del self.buffer[0]
                self.start += 1
                continue
            payload = raw[header_size:header_size + length]
            frame = {"rx_start": self.start, "rx_end": self.start + size,
                     "stm32_ms": now_ms, "version": 2 if v2 else 1,
                     "seq": raw[4] if v2 else raw[2],
                     "sysid": raw[5] if v2 else raw[3],
                     "compid": raw[6] if v2 else raw[4], "msgid": msgid,
                     "name": meta["name"] if meta else "UNKNOWN",
                     "wire_payload_length": length, "crc_ok": crc_ok,
                     "signed": signed, "signature_verified": False,
                     "incompat_flags": raw[2] if v2 else 0,
                     "payload_hex": payload.hex(), "raw_hex": raw.hex(),
                     "fields": decode_payload(msgid, payload)}
            frames.append(frame)
            self.counts["valid_crc_frames" if crc_ok else "unknown_crc_frames"] += 1
            del self.buffer[:size]
            self.start += size
        return frames


class CaptureFiles:
    def __init__(self, directory: Path, manifest: dict):
        self.directory = directory
        self.manifest = manifest
        self.files = {name: (directory / name).open("wb" if name.endswith(".bin") else "w",
                                                  **({} if name.endswith(".bin") else {"encoding": "utf-8", "newline": ""}))
                      for name in ("records.bin", "raw_rx.bin", "frames.jsonl", "stm32_frames.jsonl",
                                   "events.jsonl", "telemetry.jsonl", "positions.csv")}
        self.csv = csv.writer(self.files["positions.csv"])
        self.csv.writerow(["source", "rx_end", "stm32_ms", "seq", "sysid", "compid",
                           "time_boot_ms", "x_m", "y_m", "z_down_m", "vx_m_s", "vy_m_s", "vz_down_m_s"])
        self.buffer = bytearray()
        self.decoder = WireDecoder()
        self.by_end = {}
        self.counts = Counter()
        self.messages = Counter()
        self.last_raw_end = None
        self.previous_seq = {}
        self.last_ms = None
        (directory / "manifest.json").write_text(json_line(manifest), encoding="utf-8")

    def event(self, kind: str, **values):
        self.files["events.jsonl"].write(json_line({"type": kind, **values}))
        self.counts[kind] += 1

    def gap(self, lost: int, reason: str):
        self.event("host_capture_gap", lost_record_bytes=lost, reason=reason)
        self.buffer.clear()
        self.decoder.reset()
        self.by_end.clear()
        self.last_raw_end = None
        self.previous_seq.clear()

    def position(self, source: str, frame: dict):
        if frame["msgid"] == 32:
            f = frame["fields"]
            self.csv.writerow([source, frame["rx_end"], frame["stm32_ms"], frame["seq"],
                               frame["sysid"], frame["compid"],
                               *(f.get(k) for k in ("time_boot_ms", "x", "y", "z", "vx", "vy", "vz"))])

    def feed(self, data: bytes):
        self.files["records.bin"].write(data)
        self.counts["record_bytes"] += len(data)
        self.buffer.extend(data)
        magic = struct.pack("<I", RECORD_MAGIC)
        while len(self.buffer) >= RECORD.size:
            marker, kind, length, now_ms, rx_end = RECORD.unpack_from(self.buffer)
            limits = {1: 128, 2: 71, 3: 0, 4: 264}
            if marker != RECORD_MAGIC or kind not in limits or length > limits[kind]:
                del self.buffer[:4]
                self.counts["record_resync_bytes"] += 4
                continue
            size = (RECORD.size + length + 3) & ~3
            if len(self.buffer) < size:
                break
            payload = bytes(self.buffer[RECORD.size:RECORD.size + length])
            del self.buffer[:size]
            if kind == 1:
                start = rx_end - length
                if self.last_raw_end is not None and start != self.last_raw_end:
                    self.event("rx_offset_gap", previous=self.last_raw_end, next=start)
                    self.decoder.reset()
                    self.by_end.clear()
                    self.previous_seq.clear()
                self.last_raw_end = rx_end
                self.files["raw_rx.bin"].write(payload)
                self.counts["raw_bytes"] += length
                for frame in self.decoder.feed(payload, start, now_ms):
                    expected = (frame["crc_ok"] is True and frame["msgid"] in BASE_LENGTHS and
                                not frame["signed"] and
                                frame["incompat_flags"] == 0 and
                                (frame["wire_payload_length"] >= BASE_LENGTHS[frame["msgid"]]
                                 if frame["version"] == 1 else frame["wire_payload_length"] > 0))
                    if expected:
                        self.counts["expected_stm32_frames"] += 1
                    self.files["frames.jsonl"].write(json_line(frame))
                    self.position("computer", frame)
                    self.messages[str(frame["msgid"])] += 1
                    self.by_end[frame["rx_end"]] = frame
                    sender = (frame["sysid"], frame["compid"])
                    previous = self.previous_seq.get(sender)
                    if previous is not None and frame["seq"] != (previous + 1) % 256:
                        self.event("sequence_discontinuity", sender=sender,
                                   previous=previous, current=frame["seq"],
                                   note="可能包含过滤、重复或多来源，不能直接当作链路丢包数")
                    self.previous_seq[sender] = frame["seq"]
                # Only a near-immediate parsed event needs matching. Bound host RAM.
                while len(self.by_end) > 512:
                    self.by_end.pop(next(iter(self.by_end)))
            elif kind in (2, 4):
                prefix = 7 if kind == 2 else 9
                length_index = 5 if kind == 2 else 7
                if length < prefix or length != prefix + payload[length_index]:
                    self.event("bad_parsed_record", rx_end=rx_end)
                    continue
                v2, seq, sysid, compid = payload[:4]
                msgid = payload[4] if kind == 2 else int.from_bytes(payload[4:7], "little")
                restored_length, wire_length = payload[length_index:prefix]
                frame = {"rx_end": rx_end, "stm32_ms": now_ms, "version": 2 if v2 else 1,
                         "seq": seq, "sysid": sysid, "compid": compid, "msgid": msgid,
                         "restored_length": restored_length, "wire_payload_length": wire_length,
                         "name": METADATA.get(str(msgid), {}).get("name", "UNKNOWN"),
                         "payload_hex": payload[prefix:].hex(), "fields": decode_payload(msgid, payload[prefix:])}
                wire = self.by_end.pop(rx_end, None)
                if wire is None:
                    frame["comparison"] = "not_available"
                    self.counts["not_compared_frames"] += 1
                else:
                    expected_length = (max(wire["wire_payload_length"], BASE_LENGTHS.get(wire["msgid"], 0))
                                       if wire["version"] == 2 else wire["wire_payload_length"])
                    expected = bytes.fromhex(wire["payload_hex"]).ljust(expected_length, b"\0")
                    okay = (wire["crc_ok"] is True and wire["version"] == frame["version"] and
                            all(wire[k] == frame[k] for k in ("seq", "sysid", "compid", "msgid", "wire_payload_length")) and
                            restored_length == expected_length and
                            expected == payload[prefix:])
                    frame["comparison"] = "match" if okay else "MISMATCH"
                    self.counts["matched_frames" if okay else "mismatched_frames"] += 1
                self.files["stm32_frames.jsonl"].write(json_line(frame))
                self.position("stm32", frame)
                self.counts["stm32_parsed_frames"] += 1
            else:
                self.event("stm32_rx_gap", stm32_ms=now_ms, rx_end=rx_end,
                           note="接收层丢弃过不可信数据，未知丢弃字节未伪造为正常数据")
                self.decoder.reset()
                self.by_end.clear()
                self.previous_seq.clear()

    def telemetry(self, state: dict):
        self.files["telemetry.jsonl"].write(json_line(state))

    def summary(self) -> dict:
        counts = {key: self.counts[key] for key in
                  ("record_bytes", "raw_bytes", "stm32_parsed_frames", "matched_frames",
                   "mismatched_frames", "not_compared_frames", "expected_stm32_frames",
                   "host_capture_gap", "stm32_rx_gap", "rx_offset_gap", "record_resync_bytes")}
        wire = {key: self.decoder.counts[key] for key in
                ("valid_crc_frames", "unknown_crc_frames", "crc_fail_candidates", "unframed_bytes")}
        return {**self.counts, **counts, **wire, "messages": dict(self.messages),
                "expected_frames_without_parse": max(0, self.counts["expected_stm32_frames"] -
                                                       self.counts["matched_frames"] - self.counts["mismatched_frames"]),
                "last_retained_rx_end": self.last_raw_end,
                "trailing_wire_bytes": len(self.decoder.buffer),
                "link": "PX4 -> STM32 UART8 / TELEM3",
                "vio_input_present": self.messages["331"] > 0 or self.messages["102"] > 0,
                "limits": ["CRC匹配只验证传输和解析一致，不证明高度估计符合真实运动",
                           "此链路不能替代MicoVIO到PX4的原始串口抓包",
                           "存在缺口时raw_rx.bin仅为已保留字节的拼接，边界以records.bin和events.jsonl为准",
                           "STM32时间是软件处理时间下界，不是传感器采样时间；签名未经认证"]}

    def close(self, reason: str, error: str | None, last_state: dict | None) -> Path:
        for file in self.files.values():
            file.close()
        summary = self.summary()
        summary.update(stop_reason=reason, error=error, trailing_record_bytes=len(self.buffer))
        self.manifest.update(finished_at=datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(),
                             completed=error is None, final_board_state=last_state)
        (self.directory / "manifest.json").write_text(json_line(self.manifest), encoding="utf-8")
        (self.directory / "summary.json").write_text(json_line(summary), encoding="utf-8")
        (self.directory / "说明.txt").write_text(
            "这是STM32实际送入接收解析器的字节及其解析输出。\n"
            "先看summary.json中的mismatched_frames、缺口和CRC统计。\n"
            "frames.jsonl是电脑独立CRC检查/解码；stm32_frames.jsonl是MCU解析后的原样payload。\n"
            "positions.csv可直接比较本地Z与Vz；raw_rx.bin保留原始字节。\n"
            "records.bin保留MCU时间、RX字节偏移和接收缺口，telemetry.jsonl保留任务状态。\n"
            "没有采集到ODOMETRY不代表模块没有发送：模块到飞控通常是另一条串口链路。\n"
            "有CRC错误或缺口的片段不能用来宣称完整接收正确。\n", encoding="utf-8")
        package = self.directory.with_suffix(".zip")
        temporary = package.with_suffix(".zip.tmp")
        with zipfile.ZipFile(temporary, "w", zipfile.ZIP_DEFLATED) as archive:
            for path in sorted(self.directory.iterdir()):
                archive.write(path, path.name)
            archive.write(Path(__file__).with_name("mavlink_common.json"), "mavlink_common.json")
        temporary.replace(package)
        return package


class Recorder:
    def __init__(self, bridge, directory: Path, config_provider):
        self.bridge = bridge
        self.directory = directory
        self.config_provider = config_provider
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.worker = None
        self.package = None
        self.info = {"phase": "idle", "message": "尚未开始记录", "download_ready": False}

    def status(self) -> dict:
        with self.lock:
            return dict(self.info)

    def start(self, duration_s=60) -> dict:
        if isinstance(duration_s, bool) or not isinstance(duration_s, int) or not 5 <= duration_s <= 600:
            raise ValueError("记录时长应为 5～600 秒")
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                raise ValueError("已有记录正在进行")
            symbols, state = self.bridge.capture_begin()
            stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
            session_id = f"mavlink_{stamp}_{secrets.token_hex(3)}"
            folder = self.directory / session_id
            folder.mkdir(parents=True)
            manifest = {"format": "stm32-mavlink-recording-v2", "session_id": session_id,
                        "started_at": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(),
                        "duration_limit_s": duration_s, "initial_board_state": state,
                        "config": self.config_provider(), "completed": False}
            files = CaptureFiles(folder, manifest)
            self.stop_event = threading.Event()
            self.package = None
            self.info = {"phase": "recording", "session_id": session_id, "elapsed_s": 0,
                         "duration_s": duration_s, "raw_bytes": 0, "matched_frames": 0,
                         "mismatched_frames": 0, "capture_gaps": 0, "download_ready": False,
                         "message": "正在记录；保持电脑、J-Link 和网页服务连接"}
            self.worker = threading.Thread(target=self._run,
                                           args=(symbols, state, files, duration_s), daemon=True)
            self.worker.start()
            return self.status()

    def _run(self, symbols, initial, files: CaptureFiles, duration_s):
        start = time.monotonic()
        cursor = initial["committed"]
        previous = initial
        error = None
        reason = "user_stop"
        last_telemetry = 0.0
        stop_target = None
        stop_deadline = None
        try:
            while True:
                packet = self.bridge.capture_read(symbols, initial["build_id"], cursor)
                state = packet["state"]
                if state["rx_bytes"] < previous["rx_bytes"] or state["now_ms"] < previous["now_ms"]:
                    raise RuntimeError("记录期间 STM32 已重启或记录计数回退，本段停止")
                previous = state
                if packet["lost"]:
                    files.gap(packet["lost"], "电脑读取未跟上环形缓冲，已跳过不可信字节")
                files.feed(packet["data"])
                cursor = packet["cursor"]
                now = time.monotonic()
                if now - last_telemetry >= 0.2:
                    try:
                        files.telemetry({"computer_elapsed_s": now - start,
                                         "telemetry": self.bridge.capture_telemetry(symbols)})
                    except (OSError, RuntimeError) as exc:
                        files.event("telemetry_unavailable", error=str(exc))
                    last_telemetry = now
                with self.lock:
                    self.info.update(elapsed_s=round(now - start, 1),
                                     raw_bytes=files.counts["raw_bytes"],
                                     matched_frames=files.counts["matched_frames"],
                                     mismatched_frames=files.counts["mismatched_frames"],
                                     capture_gaps=files.counts["host_capture_gap"] + files.counts["stm32_rx_gap"])
                if files.counts["record_bytes"] >= 64 * 1024 * 1024:
                    reason = "size_limit"
                    if cursor < state["committed"]:
                        files.event("stop_backlog_unread", record_bytes=state["committed"] - cursor)
                    break
                if stop_target is None and (now - start >= duration_s or self.stop_event.is_set()):
                    reason = "duration_limit" if now - start >= duration_s else "user_stop"
                    stop_target = state["committed"]
                    stop_deadline = now + 2
                if stop_target is not None:
                    if cursor >= stop_target:
                        break
                    if now >= stop_deadline:
                        files.event("stop_backlog_unread", record_bytes=stop_target - cursor)
                        break
                # Drain backlogs promptly. Stop remains bounded even at full line rate.
                self.stop_event.wait(0.04 if cursor >= state["committed"] else 0)
        except Exception as exc:
            error = str(exc)
            reason = "connection_or_capture_error"
            files.event("recording_error", error=error)
        finally:
            with self.lock:
                self.info.update(phase="finalizing", message="正在生成日志包")
            try:
                package = files.close(reason, error, previous)
                with self.lock:
                    self.package = package
                    self.info.update(phase="error" if error else "done", download_ready=True,
                                     message=(f"记录中断，已保留现有数据：{error}" if error else "记录已完成，可以下载日志包"),
                                     summary=files.summary())
            except Exception as exc:
                with self.lock:
                    self.info.update(phase="error", message=f"日志包生成失败：{exc}")

    def stop(self) -> dict:
        with self.lock:
            worker = self.worker
            if worker is not None and worker.is_alive() and self.info["phase"] == "recording":
                self.info.update(phase="stopping", message="正在停止记录并生成日志包")
            self.stop_event.set()
        if worker is not None and worker.is_alive():
            worker.join(timeout=4)
        return self.status()

    def download(self) -> Path:
        with self.lock:
            if not self.info.get("download_ready") or self.package is None:
                raise ValueError("请先停止记录并等待日志包生成")
            return self.package
