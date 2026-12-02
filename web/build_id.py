#!/usr/bin/env python3
"""Generate a stable firmware ID from build inputs and compiler commands."""

import hashlib
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
header = Path(sys.argv[1]) if len(sys.argv) > 1 else root / "build/Debug/generated/flight_build_id.h"
inputs = {root / name for name in (
    "CMakeLists.txt", "CMakePresets.json", "STM32H743xx_FLASH.ld",
    "startup_stm32h743xx.s", "web/build_id.py",
)}
for directory in ("Core", "user_jhh", "Drivers", "ThirdParty", "cmake"):
    inputs.update(p for p in (root / directory).rglob("*")
                  if p.is_file() and p.suffix.lower() in {".c", ".h", ".s", ".cmake", ".txt"})

digest = hashlib.sha256()
for path in sorted(inputs):
    digest.update(path.relative_to(root).as_posix().encode())
    digest.update(b"\0" + hashlib.sha256(path.read_bytes()).digest())
compile_commands = header.parent.parent / "compile_commands.json"
if compile_commands.exists():
    digest.update(compile_commands.read_bytes())
content = (
    "/* Firmware ID derived from the project build inputs. */\n"
    "#ifndef FLIGHT_BUILD_ID_H\n#define FLIGHT_BUILD_ID_H\n"
    f"#define FLIGHT_BUILD_ID 0x{digest.hexdigest()[:8].upper()}u\n#endif\n"
)
header.parent.mkdir(parents=True, exist_ok=True)
if not header.exists() or header.read_text(encoding="ascii") != content:
    temporary = header.with_suffix(".tmp")
    temporary.write_text(content, encoding="ascii")
    temporary.replace(header)
