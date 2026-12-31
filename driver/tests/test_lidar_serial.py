"""Offline tests for lidar_serial.py against a fake module that follows the
firmware's handlers (decompiled firmware): auth with a random challenge,
only 0x55/0xA0/0xA1/0xAA before auth, stream on/off, point cloud replies.
Run: python3 test_lidar_serial.py"""

import hashlib
import os
import random
import struct
import sys
import threading
import tty
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import lidar_serial as ls  # noqa: E402


class FakeModule(threading.Thread):
    PRE_AUTH = {0x55, 0xA0, 0xA1, 0xAA}

    def __init__(self, fd, points):
        threading.Thread.__init__(self, daemon=True)
        self.fd, self.points = fd, points
        self.authorized, self.stream, self.key = False, False, None
        self.level, self.exp, self.gain, self.mode = 0, 1000, 1000, 0
        self.selftest = 0
        self.captures, self.ir, self.led = 0, b'', 0
        self.laser, self.exp_log, self.fail_capture = 0, [], False
        self.timings = False             # firmware >= 1.0.16 adds them to 0x1C
        self.temp = 43.5                 # >= 75: stream_on answers 2, streams anyway
        self.parser = ls.FrameParser()
        self.seen = []
        self.noise = True

    def reply(self, cmd, payload):
        frame = ls.build_frame(cmd, payload, src=2)
        if self.noise:                       # garbage + split writes, like a real UART
            os.write(self.fd, b'\x00\xAF\x12')
            for i in range(0, len(frame), 7):
                os.write(self.fd, frame[i:i + 7])
        else:
            os.write(self.fd, frame)

    def run(self):
        while True:
            try:
                data = os.read(self.fd, 4096)
            except OSError:
                return
            for src, cmd, p in self.parser.feed(data):
                self.seen.append(cmd)
                if not self.authorized and cmd not in self.PRE_AUTH:
                    continue                 # firmware: not in the pre-auth table
                self.handle(cmd, p)

    def handle(self, cmd, p):
        if cmd == 0x55:                      # payload 01: + LED and laser GPIO state
            extra = bytes((self.led, self.laser)) if p == b'\x01' else b''
            self.reply(cmd, b'\x00' + extra)
        elif cmd == 0xA0:
            value = random.randint(0, 2**31 - 1)
            rnd = bytes(random.choice(b'0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz')
                        for _ in range(4))
            text = ('%d' % value).encode() + hashlib.md5(rnd).hexdigest().encode()
            self.key = hashlib.sha256(text).digest()
            raw = struct.pack('<I', value) + rnd
            self.reply(cmd, b'\x00' + bytes(-b & 0xFF for b in raw))
        elif cmd == 0xA1:
            ok = len(p) == 32 and p == self.key
            self.authorized = self.authorized or ok
            self.reply(cmd, b'\x00' if ok else b'\x01')
        elif cmd == 0x03:
            self.reply(cmd, b'\x01\x00\x0d')
        elif cmd == 0x1D:
            self.reply(cmd, b'\x00' + bytes(range(1, 13)))
        elif cmd == 0x14:                    # fill light
            self.led = p[0]
            self.reply(cmd, b'\x00')
        elif cmd == 0x13:                    # laser
            self.laser = p[0]
            self.reply(cmd, b'\x00')
        elif cmd == 0x0E:
            self.reply(cmd, b'\x00')
        elif cmd == 0x01:                    # cmd_stream_on: laser on too
            self.stream, self.laser = True, 1
            self.reply(cmd, b'\x02' if self.temp >= 75.0 else b'\x00')
        elif cmd == 0x02:                    # cmd_stream_off: laser off too
            self.stream, self.laser = False, 0
            self.reply(cmd, b'\x00')
        elif cmd == 0x0C:                    # set_stream_mode: only with stream off
            ok = not self.stream and p[0] < 2
            if ok:
                self.mode = p[0]
            self.reply(cmd, b'\x00' if ok else b'\x01')
        elif cmd == 0x0D:
            self.reply(cmd, bytes((self.mode,)))
        elif cmd == 0x1C:                    # module temperature, float32 C
            self.reply(cmd, b'\x00' + struct.pack('<f', self.temp)
                       + (struct.pack('<4H', 10, 88, 80, 92) if self.timings else b''))
        elif cmd == 0x1E:                    # calibration: 25 float32
            self.reply(cmd, b'\x00' + struct.pack('<25f', *[i * 0.5 for i in range(25)]))
        elif cmd == 0x56:                    # IR capture (type 2 JPEG), stream must be off
            if self.stream:
                self.reply(cmd, b'\x04')
            elif self.fail_capture:
                self.reply(cmd, b'\x05')
            else:
                self.captures += 1
                self.ir = b'\xff\xd8' + bytes([self.captures]) * 4500 + b'\xff\xd9'
                self.reply(cmd, b'\x00' + len(self.ir).to_bytes(3, 'little'))
        elif cmd == 0x57:                    # IR download: 0 next chunk, 2 done
            if p[0] == 0:
                chunk, self.ir = self.ir[:2000], self.ir[2000:]
                self.reply(cmd, b'\x00' + chunk)
            else:
                self.reply(cmd, b'\x00')
        elif cmd == 0x20:                    # self test: laser + LED off after it
            self.stream = False
            self.reply(cmd, bytes((self.selftest,)))
        elif cmd == 0x04:
            if not self.stream and not self.mode:   # mode 1 skips the check
                self.reply(cmd, b'\x04')     # "please turn on stream"
            else:
                pts = self.points[::1 << self.level]
                self.reply(cmd, b'\x00' + b''.join(struct.pack('<3h', *q) for q in pts))
        elif cmd == 0x08:
            self.level = p[0]
            self.reply(cmd, b'\x00')
        elif cmd == 0x09:
            self.reply(cmd, bytes((self.level,)))
        elif cmd == 0x15:
            self.exp = int.from_bytes(p[:3], 'little')
            self.exp_log.append(self.exp)
            self.reply(cmd, b'\x00')
        elif cmd == 0x16:
            self.reply(cmd, self.exp.to_bytes(3, 'little'))
        elif cmd == 0x17:
            self.gain = int.from_bytes(p[:3], 'little')
            self.reply(cmd, b'\x00')
        elif cmd == 0x18:
            self.reply(cmd, self.gain.to_bytes(3, 'little'))


class FrameTests(unittest.TestCase):
    def test_build_matches_middleware(self):
        # FUN_0040bd4c: AF FF, len = payload + 2, src 1, cmd, payload, -sum
        f = ls.build_frame(0x13, b'\x01')
        self.assertEqual(f[:6], bytes((0xAF, 0xFF, 3, 0, 1, 0x13)))
        self.assertEqual(sum(f[:-2]) + struct.unpack('<H', f[-2:])[0] & 0xFFFF, 0)

    def test_parser_garbage_split_badcsum(self):
        p = ls.FrameParser()
        good = ls.build_frame(0x04, b'\x00' + b'\x01\x02' * 30, src=2)
        bad = bytearray(ls.build_frame(0x03, b'\x01\x00\x0d', src=2))
        bad[-1] ^= 0xFF
        stream = b'\xAF\x00junk' + bytes(bad) + good + b'\xAF'
        out = []
        for i in range(0, len(stream), 5):
            out += p.feed(stream[i:i + 5])
        self.assertEqual(out, [(2, 0x04, good[6:-2])])
        self.assertEqual(p.buf, bytearray(b'\xAF'))

    def test_points(self):
        data = struct.pack('<6h', -14400, 0, 25500, 14800, -3, 25480)
        self.assertEqual(ls.parse_points(data + b'\x07'), [[-14400, 0, 25500], [14800, -3, 25480]])

    def test_auth_key_matches_middleware_formula(self):
        # middleware FUN_0040c8f0/FUN_0040c7fc on the 8 reply bytes, written out
        raw = struct.pack('<I', 123456) + b'aZ9q'
        neg = bytes(-b & 0xFF for b in raw)
        num = '%d' % struct.unpack('<i', bytes(-b & 0xFF for b in neg[:4]))[0]
        rnd = bytes(-b & 0xFF for b in neg[4:])
        want = hashlib.sha256((num + hashlib.md5(rnd).hexdigest()).encode()).digest()
        self.assertEqual(ls.auth_key(neg), want)

    def test_unsafe_refused(self):
        d = ls.LidarSerial()
        for cmd in (0x05, 0x10, 0x12, 0x1B, 0x56, 0xAA):
            with self.assertRaises(ls.LidarError):
                d.request(cmd)


class DriverTests(unittest.TestCase):
    def setUp(self):
        master, slave = os.openpty()
        tty.setraw(master)
        self.points = [[x * 20 - 14400, 0, 25500 + x % 7] for x in range(1500)]
        self.fake = FakeModule(master, self.points)
        self.fake.start()
        self.d = ls.LidarSerial(port=os.ttyname(slave), timeout=1.0)
        self.d.open()
        self.master, self.slave = master, slave

    def tearDown(self):
        self.d.close()
        os.close(self.slave)
        # its read ends now; else it would answer on the next test's pty,
        # which gets the same fd number
        self.fake.join(5)
        os.close(self.master)

    def test_full_session(self):
        info = self.d.init()
        self.assertEqual(info['version'], '1.0.13')
        self.assertEqual(info['sn'], bytes(range(1, 13)).hex().upper())
        with self.assertRaises(ls.LidarError) as e:
            self.d.get_point_cloud()             # stream off -> status 4
        self.assertEqual(e.exception.code, 4)
        self.d.open_flow()
        self.assertEqual(self.d.get_point_cloud(), self.points)
        self.d.set_point_cloud_level(1)
        self.assertEqual(self.d.get_point_cloud_level(), 1)
        self.assertEqual(len(self.d.get_point_cloud()), 750)
        self.d.set_exposure(1234)
        self.assertEqual(self.d.get_exposure(), 1234)
        self.d.close_flow()

    def test_without_auth_module_stays_silent(self):
        with self.assertRaises(ls.LidarError):
            self.d.init(authenticate=False)      # 0x03 not allowed before auth
        self.assertIn(0x03, self.fake.seen)

    def test_not_ready(self):
        with self.assertRaises(ls.LidarError) as e:
            self.d.get_point_cloud()
        self.assertEqual(e.exception.code, ls.NOT_READY)

    def test_over_temperature_streams_anyway(self):
        # firmware cmd_stream_on: status 2 >= 75 C, laser and stream on anyway
        self.d.init()
        self.fake.temp = 76.0
        self.assertTrue(self.d.open_flow())
        self.assertTrue(self.d.over_temp)
        self.assertEqual(len(self.d.get_point_cloud()), 1500)
        self.fake.temp = 60.0
        self.assertFalse(self.d.open_flow())
        self.assertFalse(self.d.over_temp)

    def test_status_detail(self):
        # cmd_get_status: payload 01 adds the fill light and laser GPIO state
        self.d.init()
        self.assertEqual(self.d.get_status(), 0)
        self.assertEqual(self.d.get_status(True), (0, False, False))
        self.d.open_flow()                       # stream on = laser on
        self.d.set_fill_light(True)
        self.assertEqual(self.d.get_status(True), (0, True, True))
        self.d.close_flow()                      # stream off = laser off
        self.assertEqual(self.d.get_status(True), (0, True, False))

    def test_reply_start_before_reply_end(self):
        self.d.init()
        self.d.open_flow()
        t_before = ls.clock()
        self.d.get_point_cloud()
        t_end = ls.clock()
        self.assertTrue(t_before <= self.d.reply_start <= t_end)


if __name__ == '__main__':
    unittest.main(verbosity=2)
