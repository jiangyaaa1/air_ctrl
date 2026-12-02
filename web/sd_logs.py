"""SD log mailbox over the existing local OpenOCD connection."""

import re
import struct
import time

SYMBOLS = ("g_sd_log_request", "g_sd_log_response")
STATUS, SET_TIME, LIST, STAT, READ, CLEAR = range(1, 7)
CLEAR_SYMBOL = "clear_logs"
CLEAR_UPGRADE = "板上仍在运行旧版固件。请在 VS Code 烧录当前 Debug 固件以启用清除日志。"
INIT_DETAIL_SYMBOL = "g_sd_init_detail"
POWERON_SYMBOL = "g_sd_poweron_detail"
HEALTH_SYMBOL = "g_sd_log_health"
ACTIVITY_SYMBOL = "g_sd_log_activity"
CHUNK = 1024
# The firmware reserves 32 bytes per directory entry, including the newline.
LIST_MIN_PAGE_SIZE = CHUNK // 32
NAME = re.compile(
    r"(?:\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}Z_|UNSYNC_)\d{5}\.CSV"
    r"|maxicam_(?:UNSYNC_\d{5}|\d{14}_\d{4})\.LOG",
    re.ASCII,
)


class Logs:
    def __init__(self, bridge):
        self.bridge = bridge

    def _request(self, command, *, offset=0, value=0, name="", symbols=None):
        with self.bridge.lock:
            if symbols is None:
                symbols = self.bridge._matched_symbols()
            io = self.bridge.openocd
            request, response = (symbols[symbol] for symbol in SYMBOLS)
            previous = io.read_words(request, 1)[0]
            if previous:
                self._wait_for_reply(io, response, previous, "上一条请求", symbols)
            token = (previous + 1) & 0xffffffff or 1
            fields = struct.pack("<3I32s", command, offset, value, name.encode("ascii"))
            words = list(struct.unpack("<11I", fields))
            io.write_words(request + 4, words)
            actual = io.read_words(request + 4, len(words))
            if actual != words:
                index = next(i for i, (got, expected) in enumerate(zip(actual, words)) if got != expected)
                address = request + 4 + index * 4
                raise RuntimeError(f"SD 请求参数读回不一致（0x{address:08X}：读到 0x{actual[index]:08X}，"
                                   f"期望 0x{words[index]:08X}），请求未提交。")
            io.write_words(request, [token])
            actual_token = io.read_words(request, 1)[0]
            if actual_token != token:
                raise RuntimeError(f"SD 请求序号读回不一致（0x{request:08X}："
                                   f"读到 0x{actual_token:08X}，期望 0x{token:08X}）。")
            operation = {STATUS: "查询 SD 状态", SET_TIME: "同步时钟", LIST: "列出日志",
                         STAT: "读取文件大小", READ: "读取文件内容", CLEAR: "清除所有日志"}[command]
            _, result, length, storage, clock = self._wait_for_reply(
                io, response, token, operation, symbols, timeout=120 if command == CLEAR else 12)
            if result:
                error = {
                    1: "SD 卡读写失败", 3: "SD 卡尚未就绪，请检查插卡和 FAT 格式",
                    4: "找不到此日志，请刷新列表", 13: "SD 卡没有可识别的 FAT 文件系统",
                    15: "读取 SD 日志目录超过板端时限，请检查 SD 卡读写。",
                }.get(result, f"SD 日志操作失败（FatFs {result}）")
                if command == CLEAR:
                    if result == 19:
                        error = "当前固件不支持清除日志，请烧录新版固件。"
                    elif length == 4:
                        deleted = io.read_words(response + 20, 1)[0]
                        error = f"清除未完成，已删除 {deleted} 份。{error} 请刷新查看剩余文件。"
                raise RuntimeError(error)
            if length > CHUNK:
                raise RuntimeError("板端日志回复长度无效")
            count = (length + 3) // 4
            words = io.read_words(response + 20, count) if count else []
            data = struct.pack(f"<{count}I", *words)[:length]
            if io.read_words(response, 1)[0] != token:
                raise RuntimeError("板端回复已变更，请重试")
            return data, storage, clock

    @staticmethod
    def _wait_for_reply(io, address, token, operation, symbols=None, *, timeout=12):
        # The task may be mounting a card when a command arrives.
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            reply = io.read_words(address, 5)
            if reply[0] == token:
                return reply
            time.sleep(0.050)
        activity = (symbols or {}).get(ACTIVITY_SYMBOL)
        if activity is not None:
            accepted, command, stage = io.read_words(activity, 3)
            stages = {0: "空闲", 1: "处理请求", 2: "打开目录", 3: "扫描目录", 4: "关闭目录", 5: "清除日志"}
            if accepted == token:
                raise RuntimeError(f"固件已收到「{operation}」，当前停在「{stages.get(stage, stage)}」（命令 {command}）。")
            raise RuntimeError(f"SD 日志任务尚未接收「{operation}」（等待 #{token}，已接收 #{accepted}）。请确认 MCU 正在运行。")
        raise RuntimeError(f"J-Link 已读到板端 RAM，但 SD 日志任务未完成「{operation}」。")

    def list(self, offset):
        if not 0 <= offset <= 100000:
            raise ValueError("日志列表页码无效")
        with self.bridge.lock:
            symbols = self.bridge._matched_symbols()
            if HEALTH_SYMBOL in symbols:
                phase, result, hal_error, storage, clock = self.bridge.openocd.read_words(symbols[HEALTH_SYMBOL], 5)
                if storage == 0:
                    if phase == 0:
                        detail = "SD 日志任务尚未启动，请确认固件已经继续运行"
                    elif phase == 2:
                        detail = "正在初始化 SD 卡，请稍后刷新"
                    elif result == 13:
                        detail = "已读到卡，但未找到受支持的 FAT 文件系统"
                    elif result:
                        detail = f"SD 初始化未成功（FatFs {result}，SDMMC 0x{hal_error:08X}）"
                        if INIT_DETAIL_SYMBOL in symbols:
                            stage, error, cmd, response_cmd, r1 = self.bridge.openocd.read_words(symbols[INIT_DETAIL_SYMBOL], 5)
                            if stage and error:
                                operation = {1: "初始化", 2: "状态恢复", 3: "切换 4 位总线",
                                             4: "4 位初始化", 5: "1 位初始化"}.get(stage, "初始化")
                                detail += f" · {operation} CMD{cmd}，RESPCMD={response_cmd}，RESP1=0x{r1:08X}"
                                if cmd == 41 and error == 0x01000000 and r1 & 0x80000000 == 0:
                                    detail += " · 卡有响应，但上电就绪等待超时；固件将自动重试"
                                if cmd == 41 and POWERON_SYMBOL in symbols:
                                    argument, ocr, polls, elapsed = self.bridge.openocd.read_words(symbols[POWERON_SYMBOL], 4)
                                    detail += (f" · ACMD41参数=0x{argument:08X}，OCR=0x{ocr:08X}，"
                                               f"轮询{polls}次/{elapsed}ms")
                                    if argument & 0x80000000:
                                        detail += " · 初始化参数含保留位，请更新修正版固件"
                                    elif error == 0x01000000 and ocr & 0x80000000 == 0:
                                        detail += " · 若持续失败，请完全断电重插 SD 卡，并检查卡座接触及 3.3V 供电"
                    else:
                        detail = "等待 SD 卡初始化"
                    return {"files": [], "next": None, "storage": storage, "clock": clock, "detail": detail}
            else:
                _, storage, clock = self._request(STATUS, symbols=symbols)
                if storage == 0:
                    return {"files": [], "next": None, "storage": storage, "clock": clock}
            data, storage, clock = self._request(LIST, offset=offset, symbols=symbols)
        entries = data.decode("ascii", errors="replace").removesuffix("\n").split("\n") if data else []
        files = [name for name in entries if NAME.fullmatch(name)]
        return {"files": files,
                "next": offset + len(entries) if len(entries) >= LIST_MIN_PAGE_SIZE else None,
                "invalid_names": len(entries) - len(files),
                "storage": storage, "clock": clock, "can_clear": CLEAR_SYMBOL in symbols,
                "clear_hint": "" if CLEAR_SYMBOL in symbols else CLEAR_UPGRADE}

    def set_time(self):
        _, storage, clock = self._request(SET_TIME, value=int(time.time()))
        return {"storage": storage, "clock": clock}

    def clear(self):
        with self.bridge.lock:
            symbols = self.bridge._matched_symbols()
            if CLEAR_SYMBOL not in symbols:
                raise RuntimeError(CLEAR_UPGRADE)
            data, storage, _ = self._request(CLEAR, symbols=symbols)
        if len(data) != 4:
            raise RuntimeError("板端清除结果无效，请刷新日志列表。")
        return {"deleted": struct.unpack("<I", data)[0], "storage": storage}

    def size(self, name, *, symbols=None):
        if not NAME.fullmatch(name):
            raise ValueError("日志文件名无效")
        data, _, _ = self._request(STAT, name=name, symbols=symbols)
        if len(data) != 4:
            raise RuntimeError("板端日志大小无效")
        return struct.unpack("<I", data)[0]

    def download(self, name, output):
        with self.bridge.lock:
            symbols = self.bridge._matched_symbols()
            stamp = self.bridge.openocd.read_words(symbols["g_flight_build_id"], 1)[0]
            size = self.size(name, symbols=symbols)
        for offset in range(0, size, CHUNK):
            with self.bridge.lock:
                if self.bridge.openocd.read_words(symbols["g_flight_build_id"], 1)[0] != stamp:
                    raise RuntimeError("固件已变化，请刷新日志列表")
                data, _, _ = self._request(READ, offset=offset, name=name, symbols=symbols)
            expected = min(CHUNK, size - offset)
            if len(data) < expected:
                raise RuntimeError("日志在下载期间发生变化，请重试")
            output.write(data[:expected])
        return size
