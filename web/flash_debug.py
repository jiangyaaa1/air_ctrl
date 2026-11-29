#!/usr/bin/env python3
"""Flash and verify a frozen Debug ELF, then keep it for the web console."""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from openocd_session import project_openocd_sessions

root = Path(__file__).resolve().parents[1]
debug = root / "build/Debug"
openocd = Path.home() / ".local/bin/openocd"
run = sys.argv[1:] == ["--run"]

sessions = list(project_openocd_sessions())
if sessions:
    pids = ", ".join(str(pid) for pid, _ in sessions)
    sys.exit(
        f"air_ctrl 已有 OpenOCD 会话（PID {pids}）。"
        "请先停止 VS Code 调试或终止“STM32: 连接 J-Link (读取日志，保持运行)”任务，再重新烧录。"
    )

with tempfile.TemporaryDirectory(prefix="flash-", dir=debug) as folder:
    candidate = Path(folder) / "air_ctrl.elf"
    shutil.copyfile(debug / "air_ctrl.elf", candidate)
    mode = " reset" if run else ""
    command = f"program {{{candidate.relative_to(root)}}} verify{mode} exit"
    result = subprocess.run(
        [
            str(openocd),
            "-c", "gdb_port disabled",
            "-c", "tcl_port disabled",
            "-c", "telnet_port disabled",
            "-f", "openocd.cfg",
            "-c", command,
        ],
        cwd=root,
    )
    if result.returncode:
        sys.exit(f"OpenOCD 烧录失败（退出码 {result.returncode}），请查看上方的 OpenOCD 错误。")
    candidate.replace(debug / "air_ctrl.flashed.elf")
