"""Cross-check firmware receive/logs against the independent pymavlink encoder.

Dev test (run as one command from the project root):
  gcc -shared -fPIC -Iuser_jhh/core/BSP/MAVLink -Iuser_jhh/core/APP/Logger
  -IThirdParty/mavlink user_jhh/core/BSP/MAVLink/mavlink_min.c
  user_jhh/core/APP/Logger/mavlink_log.c -o /tmp/air_ctrl_mavlink_full.so
Then: python3 tests/test_mavlink_interop.py /tmp/air_ctrl_mavlink_full.so
Requires pymavlink 2.4.49 only for this development test.
"""
import ctypes as C
import json
from pathlib import Path
import struct
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pymavlink.dialects.v20 import common
from web import mavlink_recording as recording


class Parser(C.Structure):
    _fields_ = [("msgid", C.c_uint32)] + [
        (name, C.c_uint8) for name in
        ("state", "len", "index", "seq", "sysid", "compid", "ck_low", "v2")
    ] + [("crc", C.c_uint16), ("skip_remaining", C.c_uint16),
         ("payload", C.c_uint8 * 255)]


class Message(C.Structure):
    _fields_ = [("msgid", C.c_uint32), ("sysid", C.c_uint8),
                ("compid", C.c_uint8), ("len", C.c_uint8), ("payload", C.c_uint8 * 255)]


class State(C.Structure):
    _fields_ = [(name, C.c_uint32) for name in
                ("magic", "abi", "capacity", "build_id", "reserved", "committed",
                 "rx_bytes", "parsed_frames", "rx_gaps", "now_ms", "exhausted")]


def message_values(cls, meta):
    sizes = {name: count for name, kind, count in meta["fields"]}
    values = []
    for name, kind in zip(cls.fieldnames, cls.fieldtypes):
        count = sizes[name]
        if kind == "char":
            values.append(b"test"[:count or 1])
            continue
        value = 1.25 if kind in ("float", "double") else -1 if kind.startswith("int") else 1
        if name == "mavlink_version":
            value = 3
        values.append([value] * count if count else value)
    return values


def record(kind, payload, end=0):
    data = recording.RECORD.pack(recording.RECORD_MAGIC, kind, len(payload), 1000, end) + payload
    return data + bytes(-len(data) % 4)


def main(library):
    lib = C.CDLL(str(Path(library).resolve()))
    lib.mav_parse_byte.argtypes = [C.POINTER(Parser), C.c_uint8, C.POINTER(Message)]
    lib.mavlog_byte.argtypes = [C.c_uint8, C.c_uint32]
    lib.mavlog_parsed.argtypes = [C.POINTER(Message), C.POINTER(Parser), C.c_uint32]
    lib.mav_crc_extra.argtypes = [C.c_uint32]
    lib.mav_crc_extra.restype = C.c_uint16
    state = State.in_dll(lib, "g_mavlog_state")
    ring = (C.c_uint8 * recording.CAPACITY).in_dll(lib, "g_mavlog_buffer")
    encoder = common.MAVLink(None, srcSystem=1, srcComponent=1)
    parser, out = Parser(), Message()
    expected = {}
    with tempfile.TemporaryDirectory() as temporary:
        folder = Path(temporary)
        capture = recording.CaptureFiles(folder, {})
        lib.mavlog_init(123)
        cursor = 0
        for msgid, cls in sorted(common.mavlink_map.items()):
            meta = recording.METADATA[str(msgid)]
            assert cls.crc_extra == lib.mav_crc_extra(msgid), msgid
            message = cls(*message_values(cls, meta))
            wire = message.pack(encoder)
            encoder.seq = (encoder.seq + 1) % 256
            # Validate real V2 encoding, including tail trimming and 255 bytes.
            count = 0
            for byte in wire:
                lib.mavlog_byte(byte, 1000 + msgid)
                if lib.mav_parse_byte(C.byref(parser), byte, C.byref(out)):
                    count += 1
                    lib.mavlog_parsed(C.byref(out), C.byref(parser), 1000 + msgid)
            assert count == 1 and out.msgid == msgid, (msgid, count, out.msgid)
            assert out.len == max(wire[1], meta["min_size"]), msgid
            body = bytes(out.payload[:out.len])
            assert body == wire[10:10 + wire[1]].ljust(out.len, b"\0"), msgid
            reference = message.to_dict()
            reference.pop("mavpackettype")
            decoded = recording.decode_payload(msgid, body)
            assert decoded == reference, (msgid, decoded, reference)
            expected[msgid] = decoded
            end = state.committed
            assert end - cursor <= recording.CAPACITY
            raw = bytes(ring[i % recording.CAPACITY] for i in range(cursor, end))
            # Transport/Flash blocks may split a 280-byte record anywhere.
            for start in range(0, len(raw), 17):
                capture.feed(raw[start:start + 17])
            cursor = end
        summary = capture.summary()
        assert summary["matched_frames"] == len(expected) == 205, summary
        assert summary["mismatched_frames"] == 0, summary
        assert summary["expected_frames_without_parse"] == 0, summary
        assert summary["record_resync_bytes"] == 0, summary
        capture.close("test", None, None)
        decoded = {row["msgid"]: row for row in map(json.loads,
                   (folder / "stm32_frames.jsonl").read_text().splitlines())}
        assert decoded[331]["fields"] == expected[331]
        assert len(bytes.fromhex(decoded[131]["payload_hex"])) == 255
        print("PASS: independent encoder -> firmware CRC/255-byte receive -> RAM records -> Web decode: 205/205 match")

    # An old 7-byte-prefix parsed record still imports with the new reader.
    with tempfile.TemporaryDirectory() as temporary:
        capture = recording.CaptureFiles(Path(temporary), {})
        heartbeat = common.MAVLink_heartbeat_message(2, 12, 128, 6 << 16, 4, 3).pack(encoder)
        body = heartbeat[10:-2]
        prefix = bytes([1, encoder.seq, 1, 1, 0, len(body), len(body)])
        capture.feed(record(1, heartbeat, len(heartbeat)) + record(2, prefix + body, len(heartbeat)))
        assert capture.summary()["matched_frames"] == 1
        capture.close("test", None, None)
        print("PASS: legacy short-packet records remain readable")


if __name__ == "__main__":
    main(sys.argv[1])
