"""The IR camera page hardened: at most res 1 and a 4 s capture per
picture, no wildcard CORS header, the HTTP port's bind address
(--camera-bind). Ported from the development K1 Max's tests (2026-12-21).
Run from the repo root:

    python3 -m unittest discover -s driver/tests -p 'test_camera_hardening.py'
"""
import importlib.util
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
DRIVER = os.path.join(HERE, "..")
if DRIVER not in sys.path:
    sys.path.insert(0, DRIVER)
import lidar_serial as ls  # noqa: E402

spec = importlib.util.spec_from_file_location(
    "lidar_direct_hardening", os.path.join(DRIVER, "lidar-direct.py"))
dr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dr)


def _read(name):
    with open(os.path.join(DRIVER, name)) as f:
        return f.read()


class FakeDev:
    ready = True

    def __init__(self):
        self.calls = []

    def capture_jpeg(self, res=1, laser=False, timeout=15.0):
        self.calls.append((res, laser, timeout))
        return b"\xff\xd8jpeg"


class TestDirect(unittest.TestCase):
    def test_camera_bind_arg(self):
        a = dr.parse_args(["--camera-port", "8081", "--camera-bind",
                           "192.0.2.7"])
        self.assertEqual(a.camera_bind, "192.0.2.7")
        self.assertEqual(a.camera_port, 8081)
        a = dr.parse_args([])
        self.assertEqual((a.camera_bind, a.camera_port), ("", None))

    def test_camera_res_capped_and_timeout(self):
        self.assertEqual(dr.CAMERA_MAX_RES, 1)
        self.assertEqual(dr.CAMERA_CAPTURE_TIMEOUT, 4.0)
        srv = object.__new__(dr.Server)
        srv.dev = FakeDev()
        srv.flow = srv.laser = False
        srv.cam_jpeg, srv.cam_time = None, 0.0
        srv.light = lambda on: None
        for res in (3, 2, 1, 0):
            jpg, state = srv.camera_capture(res, False)
            self.assertEqual(state, "live")
        self.assertEqual([c[0] for c in srv.dev.calls], [1, 1, 1, 0])
        self.assertTrue(all(c[2] == 4.0 for c in srv.dev.calls))

    def test_camera_no_wildcard_cors(self):
        self.assertNotIn("Access-Control-Allow-Origin",
                         _read("lidar-direct.py"))

    def test_camera_binds_camera_bind(self):
        self.assertIn("web.bind((self.camera_bind, self.camera_port))",
                      _read("lidar-direct.py"))


class TestSerial(unittest.TestCase):
    def test_capture_jpeg_timeout(self):
        d = object.__new__(ls.LidarSerial)
        calls = []

        def request(cmd, payload=b"", timeout=None, _checked=False):
            calls.append((cmd, timeout))
            if cmd == ls.CAPTURE_IR:
                return b"\x00\x00\x00"
            return b""
        d.request = request
        d.pipeline = lambda *a: iter(())
        with self.assertRaises(ls.LidarError):   # 0 bytes: incomplete
            d.capture_jpeg(1, timeout=4.0)
        self.assertIn((ls.CAPTURE_IR, 4.0), calls)
        calls[:] = []
        with self.assertRaises(ls.LidarError):
            d.capture_jpeg(3)
        self.assertIn((ls.CAPTURE_IR, 15.0), calls)


if __name__ == "__main__":
    unittest.main()
