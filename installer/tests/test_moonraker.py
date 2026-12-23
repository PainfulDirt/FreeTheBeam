"""installer/ftb/moonraker.py, against a fake Moonraker on 127.0.0.1."""
import json
import os
import socket
import sys
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest import mock
from urllib.parse import parse_qs, urlsplit

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from ftb import moonraker  # noqa: E402


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, obj, code=200, raw=None):
        body = raw if raw is not None else json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def error(self, code, message):
        self.reply({"error": {"code": code, "message": message}}, code)

    def do_GET(self):
        s = self.server
        u = urlsplit(self.path)
        if u.path == "/server/info":
            if s.garbage:
                return self.reply(None, raw=b"<html>")
            state = s.states.pop(0) if len(s.states) > 1 else s.states[0]
            return self.reply({"result": {"klippy_state": state}})
        if u.path == "/printer/objects/query":
            if s.query_error:
                return self.error(s.query_error, "Klippy request timed out")
            if s.query_answer is not None:
                return self.reply({"result": s.query_answer})
            if s.print_state is None:
                return self.error(503, "Klippy Host not connected")
            assert u.query == "print_stats=state"
            return self.reply({"result": {"status": {
                "print_stats": {"state": s.print_state}}}})
        if u.path == "/server/gcode_store":
            assert parse_qs(u.query) == {"count": ["200"]}
            if s.bad is not None:
                return self.reply({"result": s.bad})
            return self.reply({"result": {"gcode_store": s.store[-200:]}})
        if u.path == "/server/webcams/list":
            if s.bad is not None:
                return self.reply({"result": s.bad})
            return self.reply({"result": {"webcams": list(s.cams.values())}})
        self.error(404, "Not Found")

    def do_POST(self):
        s = self.server
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        assert self.headers["Content-Type"] == "application/json"
        if self.path == "/printer/gcode/script":
            script = body["script"]
            s.scripts.append(script)
            if s.roll_over:
                del s.store[:]
            now = s.clock()
            s.store.append(
                {"message": script, "time": now, "type": "command"})
            s.store += [
                {"message": "// %s %d" % (script, n), "time": now,
                 "type": "response"} for n in (1, 2)]
            if s.script_error:
                return self.error(400, s.script_error)
            return self.reply({"result": "ok"})
        if self.path == "/server/webcams/item":
            s.cams[body["name"]] = body
            return self.reply({"result": {"webcam": body}})
        self.error(404, "Not Found")

    def do_DELETE(self):
        u = urlsplit(self.path)
        name = parse_qs(u.query).get("name", [None])[0]
        if u.path == "/server/webcams/item" and name in self.server.cams:
            return self.reply(
                {"result": {"webcam": self.server.cams.pop(name)}})
        self.error(404, "Webcam %s not found" % name)


class Client(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        cls.thread = threading.Thread(target=cls.server.serve_forever,
                                      args=(0.05,), daemon=True)
        cls.thread.start()
        cls.url = "http://127.0.0.1:%d" % cls.server.server_address[1]

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()

    def setUp(self):
        s = self.server
        s.states = ["ready"]
        s.print_state = "standby"
        s.garbage = False
        s.script_error = None
        s.query_error = None
        s.query_answer = None
        s.bad = None
        s.roll_over = False
        # Moonraker's clock, an hour off this one
        s.clock = lambda: time.time() - 3600
        s.scripts = []
        s.store = []
        s.cams = {}
        self.m = moonraker.Moonraker(self.url, timeout=2)

    def nobody(self):
        sock = socket.socket()
        sock.bind(("127.0.0.1", 0))
        self.addCleanup(sock.close)  # bound, not listening: refused
        return moonraker.Moonraker(
            "http://127.0.0.1:%d" % sock.getsockname()[1], timeout=0.2)

    def test_status(self):
        self.assertEqual(self.m.status(), {"klippy_state": "ready",
                                           "print_state": "standby"})

    def test_status_klippy_not_ready(self):
        self.server.states = ["startup"]
        self.server.print_state = None
        self.assertEqual(self.m.status(), {"klippy_state": "startup",
                                           "print_state": None})
        self.assertIs(self.m.idle(), True)

    def test_status_unreachable_none(self):
        m = self.nobody()
        self.assertIsNone(m.status())
        self.assertIsNone(m.idle())

    def test_status_bad_json_none(self):
        self.server.garbage = True
        self.assertIsNone(self.m.status())

    def test_idle_printing_false(self):
        for state, idle in (("printing", False), ("paused", False),
                            ("complete", True), ("standby", True)):
            self.server.print_state = state
            self.assertIs(self.m.idle(), idle, state)

    def test_gcode_returns_new_lines(self):
        self.server.store = [{"message": "// old", "type": "response",
                              "time": self.server.clock()}]
        self.assertEqual(self.m.gcode("LIDAR_STATUS"),
                         ["// LIDAR_STATUS 1", "// LIDAR_STATUS 2"])
        self.assertEqual(self.server.scripts, ["LIDAR_STATUS"])

    def test_gcode_back_to_back(self):
        for script in ("LIDAR_STATUS", "LIDAR_SETUP_CHECK"):
            self.assertEqual(self.m.gcode(script),
                             ["// %s 1" % script, "// %s 2" % script])

    def test_gcode_store_rolled_over(self):
        self.server.store = [{"message": "// old", "type": "response",
                              "time": self.server.clock()}]
        self.server.roll_over = True
        self.assertEqual(self.m.gcode("A"), ["// A 1", "// A 2"])

    def test_gcode_http_error(self):
        self.m.gcode("BEFORE")
        self.server.script_error = "Unknown command: LIDAR_STATUS"
        with self.assertRaises(moonraker.MoonrakerError) as c:
            self.m.gcode("LIDAR_STATUS")
        self.assertEqual(str(c.exception), "Unknown command: LIDAR_STATUS")
        self.assertEqual(c.exception.lines,
                         ["// LIDAR_STATUS 1", "// LIDAR_STATUS 2"])

    def test_malformed_answers(self):
        for bad in ({}, {"gcode_store": None}, {"gcode_store": [{}]},
                    {"gcode_store": "x"}, []):
            self.server.bad = bad
            with self.assertRaises(moonraker.MoonrakerError, msg=bad):
                self.m.gcode("A")
        for bad in ({}, {"webcams": None}, {"webcams": [{}]},
                    {"webcams": "x"}, []):
            self.server.bad = bad
            with self.assertRaises(moonraker.MoonrakerError, msg=bad):
                self.m.webcams()

    def test_idle_unknown_when_ready_and_query_fails(self):
        for code, answer in ((500, None), (None, {"status": {}}),
                             (None, {"status": {"print_stats": {}}})):
            self.server.query_error = code
            self.server.query_answer = answer
            self.assertEqual(self.m.status(), {"klippy_state": "ready",
                                               "print_state": None})
            self.assertIsNone(self.m.idle(), (code, answer))

    def test_wait_restarted(self):
        self.server.states = ["ready", "ready", "startup", "startup", "ready"]
        self.assertIs(self.m.wait_restarted(timeout=2, interval=0.01), True)
        self.assertEqual(self.server.states, ["ready"])  # past "startup"

    def test_wait_restarted_never_seen_down(self):
        t0 = time.time()
        self.assertIs(self.m.wait_restarted(timeout=2, interval=0.01,
                                            settle=0.1), True)
        self.assertGreaterEqual(time.time() - t0, 0.1)
        self.assertLess(time.time() - t0, 0.6)

    def test_wait_restarted_timeout(self):
        self.server.states = ["error"]
        t0 = time.time()
        self.assertIs(self.m.wait_restarted(timeout=0.1, interval=0.01),
                      False)
        self.assertLess(time.time() - t0, 0.6)

    def test_gcode_unreachable(self):
        with self.assertRaises(moonraker.MoonrakerError):
            self.nobody().gcode("LIDAR_STATUS", timeout=0.2)

    def test_wait_ready(self):
        self.server.states = ["startup", "startup", "ready"]
        self.assertIs(self.m.wait_ready(timeout=2, interval=0.01), True)
        self.server.states = ["error"]
        t0 = time.time()
        self.assertIs(self.m.wait_ready(timeout=0.1, interval=0.01), False)
        self.assertLess(time.time() - t0, 0.6)

    def test_webcam_add_remove(self):
        url = "http://192.168.1.5:8081/snapshot"
        self.assertEqual(self.m.webcams(), [])
        self.m.add_webcam("LiDAR & bed", url)
        self.assertEqual(self.server.cams["LiDAR & bed"], {
            "name": "LiDAR & bed", "service": "mjpegstreamer-adaptive",
            "stream_url": url, "snapshot_url": url, "enabled": True})
        self.assertEqual(self.m.webcams(), ["LiDAR & bed"])
        self.m.remove_webcam("LiDAR & bed")
        self.assertEqual(self.m.webcams(), [])
        with self.assertRaises(moonraker.MoonrakerError):
            self.m.remove_webcam("LiDAR & bed")


class LocalIp(unittest.TestCase):
    def test_address(self):
        socket.inet_aton(moonraker.local_ip())

    def test_no_network(self):
        with mock.patch("socket.socket", side_effect=OSError):
            self.assertEqual(moonraker.local_ip(), "127.0.0.1")


if __name__ == "__main__":
    unittest.main()
