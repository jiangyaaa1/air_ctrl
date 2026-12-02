"""Exercise the live code tree, descriptions and read-only HTTP integration."""
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from web import server
from web.code_catalog import FUNCTIONS, build_catalog, functions_in


def flatten(node):
    yield node
    for child in node.get("children", []):
        yield from flatten(child)


class CatalogTests(unittest.TestCase):
    def test_live_tree_covers_all_current_files(self):
        root = server.ROOT / "user_jhh"
        data = build_catalog(root)
        files = {item["path"]: item for item in flatten(data["root"]) if item["kind"] == "file"}
        actual = {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()}
        self.assertEqual(set(files), actual)
        self.assertEqual(len(files), data["counts"]["files"])
        self.assertTrue(all(node["summary"] for node in flatten(data["root"])))
        height = files["core/Alg/Vision/vision_height.c"]
        self.assertIn("高度", height["summary"])
        self.assertIn("vision_height_observe", [f["name"] for f in height["functions"]])

    def test_refresh_reflects_new_files_and_skips_links(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "user_jhh"
            root.mkdir()
            (root / "first.c").write_text("void first(void) {}\n")
            (root / ".secret.h").write_text("hidden")
            (root / "outside.h").symlink_to(Path(folder) / "private.h")
            (Path(folder) / "private.h").write_text("outside")
            (root / "cycle").symlink_to(root, target_is_directory=True)
            self.assertEqual(build_catalog(root)["counts"]["files"], 1)
            (root / "second.h").write_text("void second(void);\n")
            self.assertEqual(build_catalog(root)["counts"]["files"], 2)

    def test_every_current_function_has_a_specific_description(self):
        data = build_catalog(server.ROOT / "user_jhh")
        for node in flatten(data["root"]):
            for function in node.get("functions", []):
                with self.subTest(path=node["path"], function=function["name"]):
                    self.assertIn(function["name"], FUNCTIONS)
                    self.assertTrue(function["summary"].strip())
                    self.assertNotIn("尚未补充", function["summary"])

    def test_future_unknown_function_has_an_explicit_placeholder(self):
        result = functions_in("void future_module_function(void);\n")
        self.assertIn("尚未补充", result[0]["summary"])

    def test_function_scan_ignores_calls_comments_and_inline_assembly(self):
        source = '''/* void fake(void) {} */
static int helper(int x) { return x; }
void real(void)
{
  __asm__ volatile ("" ::: "memory");
  if (helper(1)) helper(2);
  else external();
  extern void local_declaration(void);
}
void interface(void);
'''
        self.assertEqual([f["name"] for f in functions_in(source)], ["helper", "real", "interface"])
        self.assertEqual(functions_in(source)[0]["scope"], "private")

    def test_http_pages_api_and_local_host_policy_without_hardware(self):
        # Feed real HTTP bytes to the handler without binding a network socket.
        class MemoryConnection:
            def __init__(self, route, host):
                self.input = io.BytesIO(f"GET {route} HTTP/1.0\r\nHost: {host}\r\n\r\n".encode())
                self.output = io.BytesIO()

            def makefile(self, *args):
                return self.input

            def sendall(self, data):
                self.output.write(data)

        def request(route, host=None):
            connection = MemoryConnection(route, host or f"127.0.0.1:{server.PORT}")
            server.Handler(connection, ("127.0.0.1", 12345), SimpleNamespace())
            headers, payload = connection.output.getvalue().split(b"\r\n\r\n", 1)
            return headers.decode(), payload

        with patch.object(server.BRIDGE, "state", side_effect=AssertionError("hardware accessed")):
            for route, content_type in (("/code", "text/html"), ("/code/", "text/html"),
                                        ("/code.js", "text/javascript"), ("/code.css", "text/css"),
                                        ("/api/code-tree", "application/json")):
                headers, payload = request(route)
                self.assertIn("200 OK", headers, route)
                self.assertIn(content_type, headers)
                if route == "/api/code-tree":
                    self.assertEqual(json.loads(payload)["root"]["name"], "user_jhh")
                else:
                    self.assertIn("script-src 'self'", headers)
            headers, payload = request("/api/code-tree", "untrusted.example")
            self.assertIn("403 Forbidden", headers)
            headers, payload = request("/api/code-tree?path=/etc")
            self.assertIn("200 OK", headers)
            self.assertEqual(json.loads(payload)["root"]["name"], "user_jhh")

    def test_missing_root_returns_a_readable_error(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(FileNotFoundError, "user_jhh"):
                build_catalog(Path(folder) / "missing")


if __name__ == "__main__":
    unittest.main()
