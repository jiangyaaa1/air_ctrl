"""Check Web/C parameter layout, migration, and version-safe SWD writes."""
import copy
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from web import server

LAYOUT_PROBE = Path(sys.argv.pop(1)).resolve()
SYMBOLS = {"g_flight_config": 0x24000000, "g_flight_config_seq": 0x24001000}


class FakeIO:
    def __init__(self, abi):
        self.memory = {SYMBOLS["g_flight_config"]: abi,
                       SYMBOLS["g_flight_config_seq"]: 0}
        self.writes = []

    def read_words(self, address, count):
        return [self.memory.get(address + 4 * i, 0) for i in range(count)]

    def write_words(self, address, words):
        self.writes.append((address, list(words)))
        self.memory.update({address + 4 * i: value for i, value in enumerate(words)})


class FlightConfigTests(unittest.TestCase):
    def test_ground_height_telemetry_layout_and_legacy(self):
        raw = subprocess.check_output([str(LAYOUT_PROBE), "safety"])
        self.assertEqual(len(raw), server.SAFETY_HEIGHT_STRUCT.size)
        bridge = server.Bridge(FakeIO(server.ABI))
        bridge._read_snapshot = lambda symbols, key, size: (2, raw[:size])
        safety = bridge._safety_status({})
        self.assertEqual(safety["height_ready"], 1)
        self.assertEqual(safety["height_age_ms"], 50)
        self.assertAlmostEqual(safety["height_agl"], 1.2, places=5)
        self.assertAlmostEqual(safety["target_height_agl"], 1.4, places=5)
        self.assertAlmostEqual(safety["px4_relative_up"], .9, places=5)
        self.assertIn("离地高度", safety["message"])
        legacy = server.SAFETY_STRUCT.pack(1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0)
        sizes = []
        def old_snapshot(symbols, key, size):
            sizes.append(size)
            return 2, legacy
        bridge._read_snapshot = old_snapshot
        self.assertNotIn("height_agl", bridge._safety_status({}))
        self.assertEqual(sizes, [len(legacy)])

    def test_web_bytes_match_c_layout(self):
        config = server.load_config()
        raw = subprocess.check_output([str(LAYOUT_PROBE)])
        self.assertEqual(raw, server.config_bytes(config))
        self.assertEqual(struct.unpack_from("<I", raw)[0], server.ABI)
        fixture = copy.deepcopy(config)
        fixture.update(target_x_m=1.25, target_y_m=-2.5,
                       extra_waypoints=[{"x_m": 4.5, "y_m": -.75, "up_m": 1.25},
                                        {"x_m": -6, "y_m": 2.25, "up_m": 1.5}],
                       waypoint_actions=["next", "hold", "hold"],
                       horizontal_tracking_accel_m_s2=7,
                       safety_tilt_limit_deg=55.5, vision_climb_rate_m_s=2.25,
                       takeoff_accel_m_s2=.75, vision_height_tolerance_m=.125,
                       vision_height_stable_speed_m_s=.25, vision_height_stable_ms=1750,
                       vision_height_align_speed_m_s=.45, vision_height_align_accel_m_s2=.75)
        fixture.update({'cam_tx_m': 0.11, 'cam_ty_m': 0.22, 'cam_tz_m': 0.33, 'cam_roll_deg': 1.25, 'cam_pitch_deg': -2.5, 'cam_yaw_deg': 12.5, 'rf_tx_m': -0.03, 'rf_ty_m': 0.04, 'rf_tz_m': 0.06, 'vis_time_mode': 1, 'vis_latency_ms': 55, 'hit_tx_m': 0.1, 'hit_ty_m': 0.2, 'hit_tz_m': 0.03, 'vision_height_approach_speed_m_s': 0.45, 'vision_height_approach_accel_m_s2': 0.75, 'vision_height_gate_calibrated': 1, 'vision_height_gate_half_m': 0.2, 'vision_height_consist_frames': 5, 'vision_height_consist_span_m': 0.08, 'vision_height_pitch_rate_rad_s': 0.7, 'vision_height_min_dist_m': 0.5, 'vision_height_max_dist_m': 15, 'vision_height_blind_lock_m': 0.65, 'vision_height_loss_lock_ms': 250, 'vision_height_window_gap_ms': 400})
        raw = subprocess.check_output([str(LAYOUT_PROBE), "fixture"])
        self.assertEqual(raw, server.config_bytes(server.validate_config(fixture)))

    def test_height_guard_parameters_and_legacy_migration(self):
        base = server.load_config()
        start = next(i for i, field in enumerate(server.FIELDS) if field[0] == "cam_tx_m")
        fields = server.FIELDS[start:]
        for name, kind, lo, hi in fields:
            cases = ((lo, True), (hi, True), (lo-1, False), (hi+1, False))
            for value, accepted in cases:
                with self.subTest(name=name, value=value):
                    config = {**base, name: value}
                    # Keep the other two distances consistent while testing a
                    # bound, then test invalid combinations independently below.
                    if name == "vision_height_min_dist_m" and accepted:
                        config["vision_height_blind_lock_m"] = max(value, .7)
                    if name == "vision_height_blind_lock_m" and accepted:
                        config["vision_height_min_dist_m"] = min(value, .6)
                    if name == "vision_height_max_dist_m" and accepted:
                        config["vision_height_blind_lock_m"] = min(value-.1, .7)
                    if accepted:
                        server.validate_config(config)
                    else:
                        with self.assertRaises(ValueError):
                            server.validate_config(config)
                    encoded = dict(config)
                    if kind == "I" and value < 0:
                        encoded[name] = value & 0xFFFFFFFF
                    result = subprocess.run([str(LAYOUT_PROBE), "validate"],
                                            input=server.config_bytes(encoded))
                    self.assertEqual(result.returncode == 0, accepted)
            for value in (True, float("nan"), float("inf")):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    server.validate_config({**base, name: value})
        for values in ({"vision_height_min_dist_m": .8, "vision_height_blind_lock_m": .7},
                       {"vision_height_blind_lock_m": 1, "vision_height_max_dist_m": 1}):
            config = {**base, **values}
            with self.assertRaises(ValueError):
                server.validate_config(config)
            self.assertNotEqual(subprocess.run([str(LAYOUT_PROBE), "validate"],
                input=server.config_bytes(config)).returncode, 0)
        legacy = {key: value for key, value in base.items()
                  if key not in {field[0] for field in fields}}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "legacy.json"
            path.write_text(json.dumps(legacy), encoding="utf-8")
            with patch.object(server, "CONFIG_PATH", path):
                self.assertEqual(server.load_config(), base)

    def test_removed_setting_is_not_in_current_config(self):
        config = server.load_config()
        self.assertNotIn("vision_lateral_speed_m_s", config)
        self.assertNotIn("vision_lateral_speed_m_s", server.generated_header(config))
        config["vision_lateral_speed_m_s"] = .6
        with self.assertRaises(ValueError):
            server.validate_config(config)

    def test_old_config_migration_preserves_other_values(self):
        old = server.load_config()
        old["horizontal_tracking_accel_m_s2"] = 8
        old["climb_rate_m_s"] = .8
        old["vision_climb_rate_m_s"] = .8
        old["safety_tilt_limit_deg"] = 34.77  # Legacy default when field is absent.
        old["vision_height_tolerance_m"] = .05
        old["vision_height_stable_speed_m_s"] = .10
        old["vision_height_stable_ms"] = 300
        old["vision_height_align_speed_m_s"] = .3
        old["vision_height_align_accel_m_s2"] = .5
        obsolete = {**old, "vision_lateral_speed_m_s": 1}
        obsolete.pop("safety_tilt_limit_deg")  # Existing saved files lack the new field.
        obsolete.pop("vision_climb_rate_m_s")
        for key in ("takeoff_accel_m_s2", "vision_height_tolerance_m",
                    "vision_height_stable_speed_m_s", "vision_height_stable_ms",
                    "vision_height_align_speed_m_s", "vision_height_align_accel_m_s2"):
            obsolete.pop(key)
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "config.json"
            header_path = Path(directory) / "flight_config_generated.h"
            config_path.write_text(json.dumps(obsolete), encoding="utf-8")
            with patch.object(server, "CONFIG_PATH", config_path), patch.object(server, "HEADER_PATH", header_path):
                migrated = server.load_config()
                self.assertEqual(migrated, old)
                server.save_config(migrated)
                self.assertEqual(server.load_config(), migrated)
                self.assertNotIn("vision_lateral_speed_m_s", header_path.read_text())
                self.assertEqual(json.loads(config_path.read_text()), migrated)

    def test_incompatible_firmware_gets_no_writes(self):
        for abi in (16, 17, 18, 19, 20, 21):
            io = FakeIO(abi)
            bridge = server.Bridge(io)
            with patch.object(bridge, "_matched_symbols", return_value=SYMBOLS):
                with self.assertRaisesRegex(RuntimeError, "参数版本不匹配"):
                    bridge.apply(server.load_config())
            self.assertEqual(io.writes, [])

    def test_removed_takeoff_settings_migrate_and_cannot_be_written(self):
        current = server.load_config()
        removed = {"takeoff_jerk_m_s3": 2, "takeoff_height_lead_m": .4}
        obsolete = {**current, **removed}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(obsolete), encoding="utf-8")
            with patch.object(server, "CONFIG_PATH", path):
                self.assertEqual(server.load_config(), current)
        header = server.generated_header(current)
        for name in removed:
            self.assertNotIn(name, current)
            self.assertNotIn(name, header)
        with self.assertRaises(ValueError):
            server.validate_config(obsolete)

    def test_matching_firmware_receives_complete_config_transaction(self):
        io = FakeIO(server.ABI)
        bridge = server.Bridge(io)
        config = server.load_config()
        with patch.object(bridge, "_matched_symbols", return_value=SYMBOLS):
            applied, _ = bridge.apply(config)
        self.assertTrue(applied)
        raw = struct.pack(f"<{server.CONFIG_STRUCT.size // 4}I",
                          *io.read_words(SYMBOLS["g_flight_config"], server.CONFIG_STRUCT.size // 4))
        self.assertEqual(raw, server.config_bytes(config))
        self.assertEqual(io.writes[0], (SYMBOLS["g_flight_config_seq"], [1]))
        self.assertEqual(io.writes[-1], (SYMBOLS["g_flight_config_seq"], [2]))

    def test_tilt_limits_match_firmware_validation_and_persist(self):
        base = server.load_config()
        for value, accepted in ((5, True), (25, True), (34.77, True),
                                (80, True), (89.99, True), (90, True),
                                (4.99, False), (90.01, False),
                                (0, False), (float("nan"), False),
                                (float("inf"), False)):
            with self.subTest(value=value):
                config = {**base, "safety_tilt_limit_deg": value}
                if accepted:
                    server.validate_config(config)
                else:
                    with self.assertRaises(ValueError):
                        server.validate_config(config)
                result = subprocess.run([str(LAYOUT_PROBE), "validate"],
                                        input=server.config_bytes(config))
                self.assertEqual(result.returncode == 0, accepted)
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "config.json"
            header_path = Path(directory) / "flight_config_generated.h"
            with patch.object(server, "CONFIG_PATH", config_path), patch.object(server, "HEADER_PATH", header_path):
                config = {**base, "safety_tilt_limit_deg": 55.5}
                server.save_config(config)
                self.assertEqual(server.load_config(), config)
                self.assertIn(".safety_tilt_limit_deg = 55.5f", header_path.read_text())

    def test_separate_vertical_speed_bounds_and_saved_values(self):
        base = server.load_config()
        for value, accepted in ((.1, True), (2.25, True), (20, True),
                                (.09, False), (20.01, False),
                                (float("nan"), False), (float("inf"), False)):
            with self.subTest(value=value):
                config = {**base, "climb_rate_m_s": .3, "vision_climb_rate_m_s": value}
                if accepted:
                    server.validate_config(config)
                else:
                    with self.assertRaises(ValueError):
                        server.validate_config(config)
                result = subprocess.run([str(LAYOUT_PROBE), "validate"],
                                        input=server.config_bytes(config))
                self.assertEqual(result.returncode == 0, accepted)
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(server, "CONFIG_PATH", Path(directory) / "config.json"), patch.object(server, "HEADER_PATH", Path(directory) / "defaults.h"):
                config = {**base, "climb_rate_m_s": .3, "vision_climb_rate_m_s": 2.25}
                server.save_config(config)
                self.assertEqual(server.load_config(), config)
                header = server.HEADER_PATH.read_text()
                self.assertIn(".climb_rate_m_s = 0.3f", header)
                self.assertIn(".vision_climb_rate_m_s = 2.25f", header)

    def test_independent_takeoff_parameters_and_bounds(self):
        base = server.load_config()
        cases = {
            "takeoff_accel_m_s2": ((.1, True), (5, True), (.09, False), (5.01, False)),
        }
        for name, values in cases.items():
            for value, accepted in (*values, (float("nan"), False), (float("inf"), False)):
                with self.subTest(name=name, value=value):
                    config = {**base, name: value}
                    if accepted:
                        server.validate_config(config)
                    else:
                        with self.assertRaises(ValueError):
                            server.validate_config(config)
                    result = subprocess.run([str(LAYOUT_PROBE), "validate"], input=server.config_bytes(config))
                    self.assertEqual(result.returncode == 0, accepted)

    def test_height_alignment_bounds_and_persistence(self):
        base = server.load_config()
        cases = {
            "vision_height_tolerance_m": ((.01, True), (.5, True), (.009, False), (.501, False)),
            "vision_height_stable_speed_m_s": ((.01, True), (1, True), (.009, False), (1.001, False)),
        }
        for name, values in cases.items():
            for value, accepted in (*values, (float("nan"), False), (float("inf"), False)):
                with self.subTest(name=name, value=value):
                    config = {**base, name: value}
                    if accepted:
                        server.validate_config(config)
                    else:
                        with self.assertRaises(ValueError):
                            server.validate_config(config)
                    result = subprocess.run([str(LAYOUT_PROBE), "validate"], input=server.config_bytes(config))
                    self.assertEqual(result.returncode == 0, accepted)
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(server, "CONFIG_PATH", Path(directory) / "config.json"), patch.object(server, "HEADER_PATH", Path(directory) / "defaults.h"):
                config = {**base, "vision_height_tolerance_m": .125,
                          "vision_height_stable_speed_m_s": .25, "vision_height_stable_ms": 750}
                server.save_config(config)
                self.assertEqual(server.load_config(), config)
                header = server.HEADER_PATH.read_text()
                self.assertIn(".vision_height_tolerance_m = 0.125f", header)
                self.assertIn(".vision_height_stable_speed_m_s = 0.25f", header)
                self.assertIn(".vision_height_stable_ms = 750u", header)

    def test_height_alignment_duration_bounds_and_integer_type(self):
        base = server.load_config()
        for ms, accepted in ((0, True), (300, True), (750, True), (10000, True), (10001, False)):
            config = {**base, "vision_height_stable_ms": ms}
            with self.subTest(ms=ms):
                if accepted:
                    server.validate_config(config)
                else:
                    with self.assertRaises(ValueError):
                        server.validate_config(config)
                result = subprocess.run([str(LAYOUT_PROBE), "validate"], input=server.config_bytes(config))
                self.assertEqual(result.returncode == 0, accepted)
        for ms in (-1, 300.5, True, float("nan"), float("inf")):
            with self.subTest(ms=ms), self.assertRaises(ValueError):
                server.validate_config({**base, "vision_height_stable_ms": ms})

    def test_alignment_motion_limits_and_saved_values(self):
        base = server.load_config()
        bounds = {
            "vision_height_align_speed_m_s": ((.05, True), (2, True), (.049, False), (2.001, False)),
            "vision_height_align_accel_m_s2": ((.1, True), (5, True), (.099, False), (5.001, False)),
        }
        for name, cases in bounds.items():
            for value, valid in (*cases, (float("nan"), False), (float("inf"), False)):
                with self.subTest(name=name, value=value):
                    config = {**base, name: value}
                    if valid:
                        server.validate_config(config)
                    else:
                        with self.assertRaises(ValueError):
                            server.validate_config(config)
                    result = subprocess.run([str(LAYOUT_PROBE), "validate"], input=server.config_bytes(config))
                    self.assertEqual(result.returncode == 0, valid)
        config = {**base, "vision_height_align_speed_m_s": .45,
                  "vision_height_align_accel_m_s2": .75}
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(server, "CONFIG_PATH", Path(directory) / "config.json"), patch.object(server, "HEADER_PATH", Path(directory) / "defaults.h"):
                server.save_config(config)
                self.assertEqual(server.load_config(), config)
                header = server.HEADER_PATH.read_text()
                self.assertIn(".vision_height_align_speed_m_s = 0.45f", header)
                self.assertIn(".vision_height_align_accel_m_s2 = 0.75f", header)


if __name__ == "__main__":
    unittest.main()
