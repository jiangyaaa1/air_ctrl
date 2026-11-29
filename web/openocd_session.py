"""Find local OpenOCD processes for this workspace and attach for log reading."""

import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
LOG_PORT = 8766


def project_openocd_sessions(proc_root=Path("/proc")):
    config = ROOT / "openocd.cfg"
    for process in proc_root.iterdir():
        if not process.name.isdecimal():
            continue
        try:
            if process.stat().st_uid != os.getuid():
                continue
            args = (process / "cmdline").read_bytes().decode("utf-8", "replace").split("\0")
            if not args or Path(args[0]).name != "openocd":
                continue
            configs = [Path(value) for flag, value in zip(args, args[1:]) if flag in ("-f", "--file")]
            cwd = (process / "cwd").resolve() if any(not path.is_absolute() for path in configs) else ROOT
            if not any((cwd / path).resolve() == config for path in configs):
                continue
        except (OSError, RuntimeError):
            continue
        port = 6666
        for flag, command in zip(args, args[1:]):
            if flag in ("-c", "--command"):
                match = re.fullmatch(r"tcl_port\s+(\d+|disabled)", command.strip())
                if match:
                    port = 0 if match[1] == "disabled" else int(match[1])
        yield int(process.name), port if 1 <= port <= 65535 else None


def main():
    sessions = list(project_openocd_sessions())
    if sessions:
        ports = ", ".join(str(port) for _, port in sessions if port)
        if ports:
            print(f"air_ctrl 已有 OpenOCD（Tcl 端口 {ports}），网页将复用该会话。", flush=True)
            return
        sys.exit("air_ctrl 已有 OpenOCD，但 Tcl 端口已禁用。请先结束该会话，再启动日志连接。")

    binary = str(Path.home() / ".local/bin/openocd")
    args = [binary, "-c", "bindto 127.0.0.1", "-c", "gdb_port disabled",
            "-c", "telnet_port disabled", "-c", f"tcl_port {LOG_PORT}",
            "-f", str(ROOT / "openocd.cfg"), "-c", "init"]
    os.execv(binary, args)


if __name__ == "__main__":
    main()
