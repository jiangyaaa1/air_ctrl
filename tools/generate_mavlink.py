#!/usr/bin/env python3
"""Regenerate Common C decoders and matching Web metadata (dev dependency only).

Generated with pymavlink 2.4.49; firmware and Web need no pymavlink at runtime.
"""
import json
from pathlib import Path

from pymavlink.generator import mavgen
from pymavlink.generator.mavparse import MAVXML

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "ThirdParty/mavlink"
XML = DEST / "message_definitions/common.xml"


def main():
    opts = mavgen.Opts(str(DEST), wire_protocol="2.0", language="C", validate=False)
    if not mavgen.mavgen(opts, [str(XML)]):
        raise SystemExit("MAVLink generation failed")
    messages, seen = {}, set()

    def visit(path):
        path = path.resolve()
        if path in seen:
            return
        seen.add(path)
        dialect = MAVXML(str(path), wire_protocol_version="2.0")
        for include in dialect.include:
            visit(path.parent / include)
        for msg in dialect.message:
            messages[str(msg.id)] = {
                "name": msg.name, "crc_extra": msg.crc_extra,
                "size": msg.wire_length, "min_size": msg.wire_min_length,
                "fields": [[f.name, f.type, f.array_length] for f in msg.ordered_fields],
            }

    visit(XML)
    metadata = {"source": "vendored MAVLink Common XML; pymavlink 2.4.49 C/JSON generation",
                "messages": dict(sorted(messages.items(), key=lambda item: int(item[0])))}
    (ROOT / "web/mavlink_common.json").write_text(
        json.dumps(metadata, separators=(",", ":")) + "\n", encoding="utf-8")
    print(f"Generated C decoders and Web fields for {len(messages)} Common messages")


if __name__ == "__main__":
    main()
