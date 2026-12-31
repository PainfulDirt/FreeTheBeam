#!/usr/bin/env python3
# k1-lidar service: the LiDAR work of lidar.py, on a helper computer.
#
# lidar.py (in Klipper on the K1) moves the toolhead; between rows it asks
# this service to capture. The service talks to the LiDAR driver on the K1
# through lidar-bridge.py, reduces the point clouds, keeps the raw captures
# on disk and runs the analysis. The K1 then only forwards bytes.
#
#   lidar_service.py --printer PRINTER_IP:7130 | --socket /tmp/ai_server_uds
#                    --allow PRINTER_IP | --allow-any
#                    [--listen 127.0.0.1:7131]
#                    [--data /var/lib/k1-lidar] [--profile helper|printer]
#
# Only --allow addresses (repeatable) may connect; --allow-any lets anyone
# (tests only). One of them is required.
#
# On the printer itself (local mode: no helper computer; Python 3.8, no
# numpy: the camera and flow-band calibrations are refused):
#   lidar_service.py --socket /tmp/ai_server_uds --listen 127.0.0.1:7131
#       --allow 127.0.0.1 --data /usr/data/printer_data/lidar
#       --profile printer
# and [lidar] service: 127.0.0.1:7131
#
# Requests and replies are one JSON object per line.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import argparse
import array
import json
import math
import os
import re
import socket
import socketserver
import stat
import threading
import time

import lidar   # the shared reduction / analysis code (lidar.py)
# (lidar.py put its own directory, lidar_checks', on sys.path)
from lidar_checks import safe_name, BadName, corrmap_migrate, \
    corrmap_grid, corrmap_at, plate_debris, surface_height, \
    layer_verdict  # noqa: E402

ETX = b"\x03"
NAN = float("nan")


class Middleware:
    """One persistent connection to the LiDAR driver: (host, port) of
    lidar-bridge.py on the printer, or the driver's unix socket path when
    it runs on this host."""

    def __init__(self, addr):
        self.addr = addr
        self.sock = None

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def _connect(self, timeout):
        """A new connection: TCP ("host", port) to lidar-bridge.py, or a
        path (optionally "unix:/path") = the driver's own unix socket (the
        driver on this host, e.g. the service on the printer itself)."""
        if isinstance(self.addr, str):
            path = self.addr[5:] if self.addr.startswith("unix:") \
                else self.addr
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                sock.settimeout(timeout)
                sock.connect(path)
            except BaseException:
                sock.close()
                raise
            return sock
        sock = socket.create_connection(self.addr, timeout)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return sock

    def call(self, msg, timeout=15.0):
        """One request, one reply; `timeout` bounds the whole call. Sent
        again (once) only when the old persistent connection turned out
        dead before any answer came: never after a timeout or a bad reply
        (the command reached the driver; self_test, photos etc. are not
        safe to repeat)."""
        deadline = time.monotonic() + timeout
        err = None
        for attempt in range(2):
            reused = self.sock is not None
            try:
                if self.sock is None:
                    self.sock = self._connect(max(0.1, min(
                        5.0, deadline - time.monotonic())))
                self.sock.settimeout(max(0.1, deadline - time.monotonic()))
                self.sock.sendall(json.dumps(msg).encode() + ETX)
                buf = b""
                while not buf.endswith(ETX):
                    left = deadline - time.monotonic()
                    if left <= 0:
                        raise socket.timeout("timed out")
                    self.sock.settimeout(left)
                    d = self.sock.recv(1 << 20)
                    if not d:
                        raise ConnectionResetError("connection closed")
                    buf += d
                return json.loads(buf[:-1].decode(errors="replace"))
            except socket.timeout as e:
                self.close()
                raise RuntimeError("no answer from the LiDAR driver (%s)"
                                   % (e,))
            except ValueError as e:
                self.close()
                raise RuntimeError("bad reply from the LiDAR driver (%s)"
                                   % (e,))
            except OSError as e:
                err = e
                self.close()
                # a fresh connection that failed, or no time left: give up
                if not reused or time.monotonic() >= deadline:
                    break
        raise RuntimeError("no answer from the LiDAR driver (%s)" % (err,))


# request keys that end up in file names (checked before any command runs)
NAME_KEYS = ("name", "job", "scan", "base", "fl", "sk", "mesh")


def _timeout(req, default):
    """The K1's timeout for this request (if it sent one), a bit shorter so
    the reply still reaches it, else the default."""
    t = req.get("timeout")
    if isinstance(t, (int, float)) and not isinstance(t, bool) and t > 0:
        return max(0.5, min(float(t) - 1.0, 600.0))
    return default


def trim_dir(data_dir, limit, min_age=600.0):
    """Keep the data folder (with its sub folders) at most `limit` bytes:
    delete our own files (.json .html .jsonl .jpg), oldest first. Files
    younger than `min_age` s (the running job's) and anything else (links,
    other names) are never touched; nothing outside the folder. Returns
    the bytes removed."""
    files, total = [], 0
    for root, dirs, names in os.walk(data_dir):    # never follows links
        for n in names:
            p = os.path.join(root, n)
            try:
                st = os.lstat(p)
            except OSError:
                continue
            if not stat.S_ISREG(st.st_mode):      # links, sockets ...
                continue
            total += st.st_size
            if n.endswith((".json", ".html", ".jsonl", ".jpg")):
                files.append((st.st_mtime, p, st.st_size))
    if total <= limit:
        return 0
    removed = 0
    young = time.time() - min_age
    for mtime, p, size in sorted(files):
        if total <= limit or mtime > young:
            break
        try:
            os.remove(p)
        except OSError:
            continue
        total -= size
        removed += size
    return removed


class Pacer:
    """lidar._TICK on the printer itself (--profile printer): after `work` s
    of analysis, rest `rest` s (about half the CPU; local-mode measurements
    on a K1 Max: the level 4/5 fit ran 38 s at 50-55 %, the first-layer
    check 24 s, total CPU idle down to 4-9 %, so Klipper had little room
    left)."""

    def __init__(self, work=0.02, rest=0.02, clock=time.monotonic,
                 sleep=time.sleep):
        self.work, self.rest = work, rest
        self.clock, self.sleep = clock, sleep
        self.t = clock()

    def __call__(self):
        if self.clock() - self.t >= self.work:
            self.sleep(self.rest)
            self.t = self.clock()


class _NullRaw:
    """--profile printer: no raw capture files (2.6-12 MB each, offline work
    only)."""

    def write(self, data):
        pass

    def close(self):
        pass


class Service:
    # scans kept in memory (rows as float32: a 126 mm PA strip at 0.4 mm is
    # ~0.75 MB); one PA+flow calibration print makes 14, and the scans of
    # the running calibration job (pf_*) are never evicted
    KEEP_SCANS = 16
    # SKEW_SCAN strips kept until skew_analyze: rows as float32
    # (580 bins: 2.3 kB a row, a list of floats was ~18 kB), at most
    # SKEW_MAX_ROWS rows in one set and SKEW_MAX_SETS sets (oldest dropped)
    SKEW_MAX_ROWS = 2000
    SKEW_MAX_SETS = 4

    def __init__(self, mw, data_dir, profile="helper"):
        self.mw = mw
        self.data_dir = data_dir
        self.profile = profile
        # a helper keeps the raw captures; the printer itself (--profile
        # printer; the K1 Max has ~130 MB RAM free, a shared /usr/data)
        # keeps 6 scans, no raw files and its data folder trimmed to the
        # newest 200 MB
        self.raw_files = True
        self.trim_bytes = 0
        # the heavy analysis (fine mesh, first-layer check) shares the
        # printer's CPU with Klipper: paced there, flat out on a helper
        lidar._TICK = None
        if profile == "printer":
            self.KEEP_SCANS = 6
            self.raw_files = False
            self.trim_bytes = 200 * 1024 * 1024
            lidar._TICK = Pacer()
        self.scans = {}
        # calibration job generation: pf_plan starts a new one; scans begun
        # since then belong to that job (stale strips of an earlier job are
        # never analysed as this one's)
        self.pf_gen = 0
        # fine bed mesh being collected: name -> [(x, ys, grouped rows)]
        self.strips = {}
        # first-layer checks: id -> {"before"/"after": {x: {y: groups}}}
        self.fl = {}
        # SKEW_SCAN strips by scan name, until skew_analyze
        self.skew = {}
        # LIDAR_XY_CHECK: the running job (lidar_xycheck.Job)
        self.xy = None
        self.lock = threading.Lock()
        os.makedirs(data_dir, exist_ok=True)

    def laser(self, on, level=0):
        if on:
            self.mw.call({"control": "set_laser_open"})
            self.mw.call({"control": "open_flow"})
            self.mw.call({"control": "set_point_cloud_level", "level": level})
        else:
            for c in ("close_flow", "set_laser_close"):
                try:
                    self.mw.call({"control": c})
                except RuntimeError:
                    pass

    def handle(self, req):
        try:
            for k in NAME_KEYS:
                # (trend_page's "mesh" is the mesh itself, not a name)
                if k in req and not (k == "mesh" and
                                     req.get("cmd") == "trend_page"):
                    req[k] = safe_name(req[k], k)
            return self._handle(req)
        except BadName as e:
            if req.get("cmd") == "frame":
                raise              # frames get no reply (Handler logs it)
            return {"ok": False, "error": str(e)}
        except ImportError as e:
            # camera / flow bands on a machine without numpy/PIL (the
            # service on the printer itself, local mode)
            if req.get("cmd") == "frame":
                raise
            return {"ok": False, "error": "%s needs the helper on a computer"
                    " with numpy/PIL (not on this machine: %s)" % (req.get("cmd"), e)}

    def trim(self):
        """--profile printer: the data folder back under trim_bytes."""
        if self.trim_bytes:
            n = trim_dir(self.data_dir, self.trim_bytes)
            if n:
                print("data folder trimmed: %.1f MB removed" % (n / 1e6,),
                      flush=True)

    def bad_frame(self, name, err):
        """A frame that could not be used: logged and counted on its scan
        (frames never get a reply: the K1 doesn't read one)."""
        s = self.scans.get(name) if isinstance(name, str) else None
        n = 0
        if s is not None:
            n = s["bad_frames"] = s.get("bad_frames", 0) + 1
        if n <= 3:
            print("bad frame for scan %r (#%d): %s" % (name, n, err),
                  flush=True)

    def _evict(self):
        # keep memory bounded: drop the oldest scans, but not the running
        # calibration job's own
        while len(self.scans) >= self.KEEP_SCANS:
            old = next((n for n, s in self.scans.items()
                        if not (n.startswith("pf_")
                                and s.get("gen") == self.pf_gen)), None)
            if old is None:
                break
            sc = self.scans.pop(old)
            if sc.get("raw"):
                sc["raw"].close()

    def _handle(self, req):
        cmd = req.get("cmd")
        if cmd == "ping":
            return {"ok": True}
        if cmd == "middleware":
            return {"ok": True, "reply": self.mw.call(
                req["msg"], _timeout(req, 15.0))}
        if cmd == "begin":
            name = req["name"]
            old = self.scans.pop(name, None)    # re-begin: a new scan
            if old is not None and old.get("raw"):
                old["raw"].close()
            self._evict()
            # the file first: a full disk must not leave the laser on
            raw = open(os.path.join(self.data_dir, name + ".raw.jsonl"),
                       "w") if self.raw_files else _NullRaw()
            try:
                hdr = {k: req[k] for k in (
                    "x", "z", "x_dir", "x_offset", "y_offset")}
                # the calibration job the scan belongs to (L12: a band file
                # left by another job is never analysed as this one's)
                hdr["job"] = req.get("job")
                raw.write(json.dumps(hdr) + "\n")
                self.laser(True, req.get("level", 0))
            except BaseException:
                raw.close()
                self.laser(False)
                raise
            self.scans[name] = {"x": req["x"], "z": req["z"],
                                "x_dir": req["x_dir"], "ys": [], "rows": [],
                                "captures": req.get("captures", 3),
                                "grid": req.get("grid"),
                                "path": req.get("path"), "frames": [],
                                "raw": raw, "t0": time.time(),
                                "gen": self.pf_gen, "job": req.get("job")}
            return {"ok": True}
        if cmd == "frame":
            # dwell scan: one frame for grid row "row", taken standing still;
            # moving scan: the frame comes with where it looked (x, y: the
            # middle of its window, span: how far it moved meanwhile)
            s = self.scans[req["name"]]
            if s.get("raw") is None:
                raise ValueError("scan %s already ended" % (req["name"],))
            pc = req["raw"].get("result", {}).get("point_cloud", [])
            if "y" in req:
                s["path"].append([req["x"], req["y"]])
                s.setdefault("moves", []).append(
                    [req.get("span", 0.0), req.get("dir", 0)])
                s.setdefault("times", []).append(req.get("t"))
                req["row"] = len(s["path"]) - 1
                s["raw"].write(json.dumps({
                    "x": req["x"], "y": req["y"], "span": req.get("span"),
                    "dir": req.get("dir"), "t": req.get("t"),
                    "caps": [pc]}) + "\n")
            elif s["path"] is not None:
                x, y = s["path"][req["row"]]
                s["raw"].write(json.dumps({"x": x, "y": y, "caps": [pc]})
                               + "\n")
            else:
                y0, y1, step = s["grid"]
                y = y0 + req["row"] * (step if y1 >= y0 else -step)
                s["raw"].write(json.dumps({"y": round(y, 4), "caps": [pc]})
                               + "\n")
            s["frames"].append((req["row"], lidar.reduce_caps([pc])))
            return None
        if cmd == "capture":
            s = self.scans[req["name"]]
            caps = []
            for i in range(s["captures"]):
                r = self.mw.call({"control": "get_point_cloud"})
                caps.append(r.get("result", {}).get("point_cloud", []))
            s["raw"].write(json.dumps({"y": req["y"], "caps": caps}) + "\n")
            s["ys"].append(round(req["y"], 4))
            s["rows"].append(lidar.reduce_caps(caps))
            return {"ok": True, "points": sum(len(c) for c in caps)}
        if cmd == "end":
            self.laser(False)          # whatever happens below
            s = self.scans.get(req["name"])
            if s is None or s.get("raw") is None:
                return {"ok": False, "error": "scan %s not here (or ended)"
                        % (req["name"],)}
            s["raw"].close()
            s["raw"] = None
            if s["path"] is not None:
                # sparse points: a missed one stays empty
                s["ys"] = [p[1] for p in s["path"]]
                s["rows"] = [array.array("f", [NAN]) * lidar.NBINS
                             for p in s["path"]]
                for r, prof in s["frames"]:
                    s["rows"][r] = prof
                s["n_frames"] = len(s["frames"])
                s["frames"] = []
                if s.get("moves"):
                    self.save_moving(req["name"], s)
            elif s["grid"]:
                ys, rows = fill_rows(s["frames"], *s["grid"])
                s["ys"] = ys
                s["rows"] = [array.array("f", r) for r in rows]
                s["n_frames"] = len(s["frames"])
                s["frames"] = []
            self.save(req["name"], s)
            return {"ok": True, "rows": len(s["ys"]),
                    "frames": s.get("n_frames"),
                    "bad_frames": s.get("bad_frames", 0),
                    "seconds": round(time.time() - s["t0"], 1)}
        if cmd == "pa_analyze":
            base = self.scans.get(req["base"])
            scan = self.scans.get(req["scan"])
            if base is None or scan is None:
                return {"ok": False, "error": "scan %s/%s not here" % (
                    req["base"], req["scan"])}
            if base["ys"] != scan["ys"] or base["x"] != scan["x"]:
                return {"ok": False,
                        "error": "base and scan don't cover the same rows"}
            test = req["test"]
            line_x = [test["x0"] + i * test["pitch"]
                      for i in range(len(test["pa"]))]
            A = [lidar.line_areas(b, r, scan["x"], scan["x_dir"], line_x)
                 for b, r in zip(base["rows"], scan["rows"])]
            res = lidar.pa_fit(scan["ys"], A, test)
            with open(os.path.join(self.data_dir, "pa_result.json"),
                      "w") as f:
                json.dump(dict(res, areas=A, ys=scan["ys"]), f)
            return {"ok": True, "result": res}
        if cmd == "offset_analyze":
            scan = self.scans.get(req["scan"])
            if scan is None:
                return {"ok": False, "error": "scan %s not here" % (
                    req["scan"],)}
            res = lidar.cross_fit(scan, req["test"])
            with open(os.path.join(self.data_dir, req["scan"] + ".fit.json"),
                      "w") as f:
                json.dump(res, f)
            return {"ok": True, "result": res}
        if cmd == "heights":
            # line-centre heights of a scan, one per row (twist spots)
            scan = self.scans.get(req["scan"])
            if scan is None:
                return {"ok": False, "error": "scan %s not here" % (
                    req["scan"],)}
            hs = lidar.strip_column(scan["rows"], req.get("half_x", 3.0))
            return {"ok": True, "ys": scan["ys"],
                    "h": [round(h, 5) if h == h else None for h in hs]}
        if cmd == "mesh_fast":
            # sparse bed mesh: one path scan, a few frames per grid point
            scan = self.scans.get(req["scan"])
            if scan is None:
                return {"ok": False, "error": "scan %s not here" % (
                    req["scan"],)}
            res = lidar.mesh_points(scan["path"], scan["rows"], req["xs"],
                                    req["ys"], req.get("half_x", 3.0),
                                    req.get("twist"), req.get("half_y", 1.5))
            if res["ok"] and scan.get("moves"):
                res["lag"] = lidar.direction_lag(
                    scan["path"], scan["rows"], scan["moves"],
                    req.get("half_x", 3.0))
            self.save_mesh(req, res)
            return {"ok": True, "result": res}
        if cmd == "mesh_strip":
            # fine bed mesh: keep a strip as 0.5mm groups until mesh_fine
            scan = self.scans.get(req["scan"])
            if scan is None:
                return {"ok": False, "error": "scan %s not here" % (
                    req["scan"],)}
            if req.get("first"):
                self.strips[req["mesh"]] = []
            self.strips.setdefault(req["mesh"], []).append(
                (scan["x"], list(scan["ys"]),
                 [lidar.group_row(r) for r in scan["rows"]]))
            return {"ok": True}
        if cmd == "mesh_fine":
            strips = self.strips.get(req["mesh"])
            if not strips:
                return {"ok": False, "error": "no strips for %s" % (
                    req["mesh"],)}
            res, hmap = lidar.mesh_fine(
                strips, req["xs"], req["ys"], req.get("x_dir", -1.0),
                req.get("half_x", 3.0), req.get("half_y", 2.0),
                req.get("twist"), touches=req.get("touches"),
                max_order=req.get("max_order", 3))
            if res["ok"]:
                # the full-resolution height map, kept for looking at the
                # plate over time (dents, PEI wear)
                hmap.update(req.get("meta") or {})
                stamp = time.strftime("%Y%m%d-%H%M%S")
                for fn in ("heightmap-%s.json" % (stamp,),
                           "heightmap-latest.json"):
                    with open(os.path.join(self.data_dir, fn), "w") as f:
                        json.dump(hmap, f)
                res["map_file"] = os.path.join(
                    self.data_dir, "heightmap-%s.json" % (stamp,))
            self.save_mesh(req, res)
            return {"ok": True, "result": res}
        if cmd == "fl_begin":
            # one check at a time; an old one is dropped
            self.fl = {req["fl"]: {"before": {}, "after": {}}}
            return {"ok": True}
        if cmd == "fl_strip":
            # a strip of the first-layer check, kept as 0.5mm groups by row
            scan = self.scans.get(req["scan"])
            fl = self.fl.get(req["fl"])
            if scan is None or fl is None:
                return {"ok": False, "error": "scan %s / check %s not here"
                        % (req["scan"], req["fl"])}
            fl[req["phase"]][scan["x"]] = dict(
                (round(y, 3), lidar.group_row(r))
                for y, r in zip(scan["ys"], scan["rows"]))
            return {"ok": True}
        if cmd == "fl_analyze":
            fl = self.fl.get(req["fl"])
            if fl is None:
                return {"ok": False, "error": "check %s not here" % (
                    req["fl"],)}
            res = fl_report(self.data_dir, req["fl"], req["plan"], fl,
                            req.get("meta") or {})
            self.trim()
            return {"ok": True, "result": res}
        if cmd == "skew_strip":
            # SKEW_SCAN: the strips of one scan, every bin (the sides along
            # Y are found along the profile)
            scan = self.scans.get(req["scan"])
            if scan is None:
                return {"ok": False, "error": "scan %s not here" % (
                    req["scan"],)}
            sk = req["sk"]
            if req.get("first"):
                self.skew.pop(sk, None)
            if sk not in self.skew:
                # a new set: the oldest ones go (memory, L3)
                while len(self.skew) >= self.SKEW_MAX_SETS:
                    self.skew.pop(next(iter(self.skew)))
                self.skew[sk] = []
            strips = self.skew[sk]
            n = sum(len(st[1]) for st in strips) + len(scan["ys"])
            if n > self.SKEW_MAX_ROWS:
                self.skew.pop(sk, None)
                return {"ok": False, "error": "skew scan %s: too many rows"
                        " (%d, at most %d)" % (sk, n, self.SKEW_MAX_ROWS)}
            strips.append((scan["x"], list(scan["ys"]),
                           [array.array("f", r) for r in scan["rows"]]))
            return {"ok": True}
        if cmd == "skew_analyze":
            strips = self.skew.pop(req["sk"], None)
            if not strips:
                return {"ok": False, "error": "no strips for %s" % (
                    req["sk"],)}
            res = lidar.skew_measure(strips, req.get("x_dir", -1.0))
            d = os.path.join(self.data_dir, "skew")
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, req["sk"] + ".json"), "w") as f:
                json.dump({"rot": req.get("rot", 0.0), "result": res,
                           "meta": req.get("meta") or {}}, f)
            return {"ok": True, "result": res}
        if cmd == "skew_solve":
            d = os.path.join(self.data_dir, "skew")
            scans = []
            for n in req["names"]:
                n = safe_name(n, "skew scan")
                try:
                    with open(os.path.join(d, n + ".json")) as f:
                        s = json.load(f)
                except (OSError, ValueError):
                    return {"ok": False, "error": "no skew scan %s" % (n,)}
                if not s["result"].get("ok"):
                    return {"ok": False, "error": "skew scan %s failed: %s"
                            % (n, s["result"].get("reason"))}
                scans.append((s["rot"], s["result"]))
            res = lidar.skew_solve(scans, req.get("printed_skew", 0.0),
                                   req.get("length", 100.0))
            with open(os.path.join(d, "solve-%s.json" % (
                    time.strftime("%Y%m%d-%H%M%S"),)), "w") as f:
                json.dump({"names": req["names"], "result": res}, f)
            return {"ok": True, "result": res}
        if cmd == "corrmap_get":
            # the learned first-layer map of one plate (raw cells; the
            # plugin filters, clamps and applies it)
            plate = req.get("plate")
            if not isinstance(plate, str) or not plate:
                plate = "unknown"
            cm = corrmap_load(self.data_dir)
            cells = cm["plates"].get(plate)
            return {"ok": True, "cell": float(cm.get("cell", 10.0)),
                    "cells": cells if isinstance(cells, dict) else {}}
        if cmd == "trend_log":
            return self.trend_log(req.get("kind"), req.get("rec"))
        if cmd == "plate_check":
            return self.plate_check(req)
        if cmd == "purge_analyze":
            return self.purge_analyze(req)
        if cmd == "layer_analyze":
            return self.layer_analyze(req)
        if cmd == "trend_page":
            return self.trend_page(req)
        if cmd == "benchmark_save":
            # MESH_BENCHMARK: the run as JSON + an HTML page, kept per run
            d = os.path.join(self.data_dir, "benchmarks")
            os.makedirs(d, exist_ok=True)
            stamp = safe_name(req["run"].get("stamp")
                              or time.strftime("%Y%m%d-%H%M%S"), "stamp")
            base = os.path.join(d, "bench-%s" % (stamp,))
            with open(base + ".json", "w") as f:
                json.dump(req["run"], f)
            with open(base + ".html", "w") as f:
                f.write(benchmark_html(req["run"]))
            return {"ok": True, "json": base + ".json",
                    "html": base + ".html"}
        # --- camera calibrations (numpy / PIL: imported only here)
        if cmd == "auto_exposure":
            return self.auto_exposure(req.get("min_cover", 0.95))
        if cmd == "photo":
            return self.photo(req)
        if cmd in ("xy_begin", "xy_photo", "xy_exposure", "xy_finish"):
            return self.xy_check(cmd, req)
        if cmd == "pf_plan":
            import lidar_pa_flow
            self.pf_gen += 1        # a new calibration job starts
            return dict(lidar_pa_flow.plan_pa_flow(req["params"]), ok=True)
        if cmd == "offset_plan":
            import lidar_pa_flow
            return dict(lidar_pa_flow.plan_offset_cross(req["params"]),
                        ok=True)
        if cmd == "pf_analyze":
            return self.pf_analyze(req)
        if cmd == "offset_cam":
            return self.offset_cam(req)
        return {"ok": False, "error": "unknown command %r" % (cmd,)}

    # plate_check: the scans of this job it looks at, and the most
    # debris groups a reply carries (the worst ones)
    PLATE_SCANS = re.compile(r"(mesh_fast|mesh_s\d+|fl_b\d+)\Z")
    PLATE_MAX_DEBRIS = 50

    def plate_check(self, req):
        """Debris on the plate in this job's bed-mesh and bare-plate scans
        (req["scans"]: the names the plugin began in this job; only those that
        are still here and ended count). Every frame is grouped without the
        spike filter (it would drop the bumps looked for) into 1 mm groups
        along the laser line, and lidar_checks.plate_debris runs per strip
        (path scans: per column). -> {"ok", "job", "rows": frames used,
        "debris": [[x, y, residual_mm]] (worst first, at most
        PLATE_MAX_DEBRIS)}"""
        scans = req.get("scans", [])
        if not isinstance(scans, list):
            return {"ok": False, "error": "plate_check: scans must be a"
                    " list"}
        thr = req.get("threshold", 0.10)
        if isinstance(thr, bool) or not isinstance(thr, (int, float)) \
                or not math.isfinite(thr) or thr <= 0:
            return {"ok": False, "error": "plate_check: bad threshold %r"
                    % (thr,)}
        rows, debris = 0, []
        for name in scans:
            if not isinstance(name, str) or not self.PLATE_SCANS.match(name):
                continue
            s = self.scans.get(name)
            if s is None or s.get("raw") is not None:
                continue      # gone (evicted) or still running
            rows += len(s["rows"])
            debris.extend(plate_scan_debris(s, float(thr)))
        debris.sort(key=lambda d: -d[2])
        return {"ok": True, "job": req.get("job"), "rows": rows,
                "debris": [[round(x, 2), round(y, 2), round(r, 3)]
                           for x, y, r in debris[:self.PLATE_MAX_DEBRIS]]}

    # purge_analyze: the purge patch's own scans, before and after
    PURGE_SCANS = re.compile(r"purge_[ab]\d+\Z")

    def purge_analyze(self, req):
        """The purge patch's thickness: lidar.fl_analyze on its two strip
        scans (plan "before" / "after": names, both ended, the same strip
        and rows), with the patch rectangle (req["patch"]: [x, y, w, d],
        bed mm) as the only object and no bias (the printer takes it off).
        -> {"ok": True, "job", "median_raw": mm or None (no result),
        "coverage": the patch's printed share or None, "reason"}"""
        patch = req.get("patch")
        plan = req.get("plan")
        if not isinstance(plan, dict):
            return {"ok": False, "error": "purge_analyze: plan must be an"
                    " object"}
        if not (isinstance(patch, list) and len(patch) == 4
                and all(_finite(v) for v in patch)
                and patch[2] > 0 and patch[3] > 0):
            return {"ok": False, "error": "purge_analyze: patch must be"
                    " [x, y, w, d] (w, d above 0)"}
        for k in ("z_before", "z_after", "height"):
            if not _finite(plan.get(k)):
                return {"ok": False, "error": "purge_analyze: bad %s %r"
                        % (k, plan.get(k))}
        if not 0 < plan["height"] <= 1.0:
            return {"ok": False, "error": "purge_analyze: bad height %r"
                    % (plan["height"],)}
        ramp = plan.get("line_ramp")
        if ramp is not None and not _finite(ramp):
            return {"ok": False, "error": "purge_analyze: bad line_ramp"}
        scans = []
        for k in ("before", "after"):
            name = plan.get(k)
            if not isinstance(name, str) or not self.PURGE_SCANS.match(name):
                return {"ok": False, "error": "purge_analyze: bad %s scan"
                        " %r" % (k, name)}
            s = self.scans.get(name)
            if s is None or s.get("raw") is not None or s.get("path"):
                return {"ok": False, "error": "purge_analyze: scan %s not"
                        " here (or not ended)" % (name,)}
            scans.append(s)
        b, a = scans
        if b["x"] != a["x"] or list(b["ys"]) != list(a["ys"]) \
                or len(b["ys"]) < 3 or len(b["rows"]) != len(b["ys"]) \
                or len(a["rows"]) != len(a["ys"]):
            return {"ok": False, "error": "purge_analyze: the scans don't"
                    " cover the same rows"}
        x, y, w, d = [float(v) for v in patch]
        ys = [round(v, 3) for v in b["ys"]]
        step = abs(ys[1] - ys[0]) or 1.0
        fplan = {"strips": [b["x"]], "ys": ys,
                 "x_dir": float(b.get("x_dir", -1.0)),
                 "z_before": float(plan["z_before"]),
                 "z_after": float(plan["z_after"]),
                 "height": float(plan["height"]), "bias": 0.0,
                 "line_ramp": float(ramp or 0.0), "step": step,
                 "objects": [{"name": "purge_patch", "polygon": [
                     (x, y), (x + w, y), (x + w, y + d), (x, y + d)]}]}
        before = {b["x"]: [lidar.group_row(r) for r in b["rows"]]}
        after = {b["x"]: [lidar.group_row(r) for r in a["rows"]]}
        res, tmap = lidar.fl_analyze(fplan, before, after)
        del before, after, tmap
        objs = res.get("objects") or []
        cov = objs[0].get("coverage") if objs else None
        med = res.get("median") if res.get("ok") else None
        return {"ok": True, "job": req.get("job"),
                "median_raw": med if _finite(med) else None,
                "coverage": cov if _finite(cov) else None,
                "cells": res.get("cells"), "reason": res.get("reason")}

    # layer_analyze: the layer check's strips, one per object
    LAYER_SCANS = re.compile(r"layer_s\d+\Z")
    LAYER_MAX_OBJECTS = 64

    def layer_analyze(self, req):
        """The layer check: per object (req["objects"]: [{"name", "scan"}],
        a strip along Y through its middle) the surface heights along the
        line centre (lidar_checks.surface_height with req["nozzle_z"], the
        nozzle's height in the scan, and req["zero"], the LiDAR distance
        with the nozzle on the plate) and lidar_checks.layer_verdict
        against req["top"]. A scan that is not here or not ended gives
        "no_data". -> {"ok": True, "job", "objects": [{"name", "verdict",
        "median", "rows"}]}"""
        objs = req.get("objects")
        if not isinstance(objs, list) or len(objs) > self.LAYER_MAX_OBJECTS \
                or not all(isinstance(o, dict) for o in objs):
            return {"ok": False, "error": "layer_analyze: objects must be a"
                    " list of objects (at most %d)" % (
                        self.LAYER_MAX_OBJECTS,)}
        for k in ("nozzle_z", "zero", "top"):
            if not _finite(req.get(k)):
                return {"ok": False, "error": "layer_analyze: bad %s %r"
                        % (k, req.get(k))}
        nz, zero, top = (float(req[k]) for k in ("nozzle_z", "zero", "top"))
        out = []
        for o in objs:
            name, scan = o.get("name"), o.get("scan")
            s = self.scans.get(scan) if isinstance(scan, str) and \
                self.LAYER_SCANS.match(scan) else None
            heights = []
            if s is not None and s.get("raw") is None:
                for h in lidar.strip_column(s["rows"]):
                    lidar._tick()
                    if h == h:       # -distance; NaN: nothing seen
                        heights.append(surface_height(-h, nz, zero))
            verdict, med = layer_verdict(heights, top)
            out.append({"name": str(name), "verdict": verdict,
                        "median": None if med is None else round(med, 4),
                        "rows": len(heights)})
        return {"ok": True, "job": req.get("job"), "objects": out}

    # trend_log: one JSON line per record in trend/<kind>.jsonl (LiDAR
    # pre-flight and print checks; the trend page reads them)
    TREND_KINDS = ("preflight", "soak", "plate", "purge", "layer", "vars")
    TREND_MAX_REC = 16 * 1024
    TREND_MAX_FILE = 1024 * 1024

    def trend_log(self, kind, rec):
        """Append rec to trend/<kind>.jsonl (kinds: TREND_KINDS only); a
        record over TREND_MAX_REC bytes is refused, a file over
        TREND_MAX_FILE loses its oldest half (whole lines)."""
        if not isinstance(kind, str) or kind not in self.TREND_KINDS:
            return {"ok": False, "error": "trend_log: unknown kind %r"
                    % (kind,)}
        if not isinstance(rec, dict):
            return {"ok": False, "error": "trend_log: the record is not an"
                    " object"}
        line = json.dumps(rec, sort_keys=True) + "\n"
        if len(line.encode()) > self.TREND_MAX_REC:
            return {"ok": False, "error": "trend_log: record over %d bytes"
                    % (self.TREND_MAX_REC,)}
        d = os.path.join(self.data_dir, "trend")
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, kind + ".jsonl")
        # (the caller holds svc.lock: one request at a time)
        with open(path, "a") as f:
            f.write(line)
        if os.path.getsize(path) > self.TREND_MAX_FILE:
            with open(path, "rb") as f:
                data = f.read()
            cut = data.find(b"\n", len(data) // 2)
            tmp = path + ".tmp"
            with open(tmp, "wb") as f:
                f.write(data[cut + 1:] if cut >= 0 else b"")
            os.replace(tmp, path)
        return {"ok": True}

    # trend_page: the page, made by a helper computer's service only
    TREND_PAGE = "trend.html"
    TREND_PAGE_MODE = 0o640       # group k1lidar (the service's) reads it
    TREND_MESH_MAX = 100          # points per mesh axis
    TREND_READ_MAX = 2000         # newest records per kind read

    def trend_page(self, req):
        """req["vars"] (the saved lidar_* / fl_* variables; optional)
        appended as a snapshot to trend/vars.jsonl (lidar_trend.snapshot_vars:
        the drawn ones and small others, within TREND_MAX_REC), req["mesh"]
        ({"xs", "ys", "matrix"}; optional, else the last one sent) kept in
        trend/mesh.json, and the page (lidar_trend.render) written to
        <data>/trend.html (mode 0640) through a temp file and os.replace.
        Refused in the k1 profile."""
        if self.profile == "printer":
            return {"ok": False, "error": "the trend page needs a helper"
                    " computer"}
        variables, mesh = req.get("vars"), req.get("mesh")
        if variables is not None and not isinstance(variables, dict):
            return {"ok": False, "error": "trend_page: vars must be an"
                    " object"}
        if mesh is not None:
            mesh = trend_mesh(mesh, self.TREND_MESH_MAX)
            if mesh is None:
                return {"ok": False, "error": "trend_page: bad mesh (xs, ys:"
                        " numbers, matrix: len(ys) rows of len(xs))"}
        import lidar_trend       # helper/lidar_trend.py (not on a printer)
        d = os.path.join(self.data_dir, "trend")
        os.makedirs(d, exist_ok=True)
        if variables is not None:
            snap = lidar_trend.snapshot_vars(variables,
                                             self.TREND_MAX_REC - 256)
            r = self.trend_log("vars", {
                "time": time.strftime("%Y-%m-%d %H:%M:%S"), "vars": snap})
            if not r.get("ok"):
                return r
        mesh_path = os.path.join(d, "mesh.json")
        if mesh is not None:
            write_atomic(mesh_path, json.dumps(mesh).encode())
        else:
            try:
                with open(mesh_path) as f:
                    mesh = trend_mesh(json.load(f), self.TREND_MESH_MAX)
            except (OSError, ValueError):
                mesh = None
        logs = dict((k, read_jsonl(os.path.join(d, k + ".jsonl"),
                                   self.TREND_READ_MAX))
                    for k in self.TREND_KINDS)
        snapshots = logs.pop("vars")
        page = lidar_trend.render(snapshots, logs, mesh, heat_svg=_heat_svg)
        path = os.path.join(self.data_dir, self.TREND_PAGE)
        write_atomic(path, page.encode(), self.TREND_PAGE_MODE)
        return {"ok": True, "path": path, "snapshots": len(snapshots)}

    EXPOSURES = (1000, 2000, 4000, 8000)
    FULL_LINE = 1520          # level 0 points of a fully seen line

    def auto_exposure(self, min_cover=0.95):
        """The lowest exposure that sees (nearly) the whole laser line: dark
        or glossy plates need more light (black smooth PEI ~4000, textured
        PEI 1000). Left set in the module (RAM only)."""
        self.laser(True, 0)
        table, xr = [], {}
        try:
            for e in self.EXPOSURES:
                self.mw.call({"control": "set_laser_exposure", "exposure": e})
                best = []
                for _ in range(3):
                    r = self.mw.call({"control": "get_point_cloud"})
                    pc = r.get("result", {}).get("point_cloud", [])
                    best.append(len(pc))
                    if pc and len(pc) >= max(best):
                        xs = [p[0] for p in pc]
                        xr[e] = [round(min(xs) / 1000.0, 2),
                                 round(max(xs) / 1000.0, 2)]
                table.append([e, sorted(best)[1]])
            top = max(n for e, n in table)
            if top < 0.5 * self.FULL_LINE:
                return {"ok": False, "error": "LiDAR sees less than half of"
                        " the line at exposure %d (%d points): clean the"
                        " window? plate in place?" % (table[-1][0], top)}
            e = next(e for e, n in table if n >= min_cover * top)
            self.mw.call({"control": "set_laser_exposure", "exposure": e})
        finally:
            self.laser(False)
        return {"ok": True, "exposure": e, "points": dict(table)[e],
                "x_range": xr.get(e, [-14.0, 14.0]), "table": table}

    def photo(self, req):
        """One fill-light (or laser) picture through the driver, stored as
        photos/<job>/<name>.jpg with its pose."""
        import base64
        import lidar_camera   # numpy/PIL: refused before any picture
        t0 = time.time()
        r = self.mw.call({"control": "ir_photo", "light": req.get("light", 1),
                          "laser": req.get("laser", 0),
                          "exposure": req.get("exposure", 1000), "res": 3},
                         timeout=_timeout(req, 40.0))
        res = r.get("result", {})
        if res.get("code") or "jpeg" not in res:
            return {"ok": False, "error": "photo %s failed (code %s)" % (
                req["name"], res.get("code"))}
        data = base64.b64decode(res["jpeg"])
        d = os.path.join(self.data_dir, "photos", str(req["job"]))
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, req["name"] + ".jpg"), "wb") as f:
            f.write(data)
        meta = dict((k, req.get(k)) for k in ("x", "y", "z", "exposure",
                                              "light", "laser"))
        meta.update(intr=res.get("intr"), time=time.time())
        with open(os.path.join(d, req["name"] + ".json"), "w") as f:
            json.dump(meta, f)
        try:
            med = float(lidar_camera.np.median(lidar_camera.load_gray(data)))
        except Exception:     # the picture is stored; brightness is a hint
            med = None
        return {"ok": True, "file": os.path.join(d, req["name"] + ".jpg"),
                "bytes": len(data), "secs": round(time.time() - t0, 2),
                "intr": res.get("intr"), "median": med}

    # LIDAR_XY_CHECK's photo folders that go after the run (KEEP=1: xykeep_*)
    XY_JOB = re.compile(r"xy_\d{8}-\d{6}\Z")

    def _xy_clean(self):
        """The photo folders of finished or broken off LIDAR_XY_CHECK runs."""
        base = os.path.join(self.data_dir, "photos")
        for job in os.listdir(base) if os.path.isdir(base) else ():
            d = os.path.join(base, job)
            if not self.XY_JOB.match(job) or os.path.islink(d):
                continue
            try:
                for n in os.listdir(d):
                    if n.endswith((".jpg", ".json")):
                        os.remove(os.path.join(d, n))
                os.rmdir(d)
            except OSError as e:
                print("photos of %s not removed: %s" % (job, e), flush=True)

    def xy_check(self, cmd, req):
        """LIDAR_XY_CHECK (lidar_xycheck.py): xy_begin {job, diagonal, rows},
        xy_photo {job, kind test|fwd|rev, row, i, name + photo()'s keys},
        xy_exposure {job}, xy_finish {job} -> lines, results, json, html."""
        if not self.raw_files:           # --profile printer
            return {"ok": False, "error": "LIDAR_XY_CHECK is calculated on"
                    " the helper computer only (service runs on the printer)"}
        import lidar_xycheck as xc
        if cmd == "xy_begin":
            if self.xy is not None:
                self.xy.close()
            self._xy_clean()
            self.xy = xc.Job(req["job"], req["rows"], bool(req["diagonal"]))
            return {"ok": True}
        job = self.xy
        if job is None or job.name != req.get("job"):
            return {"ok": False, "error": "no XY check %s here (the service"
                    " was restarted?)" % (req.get("job"),)}
        try:
            if cmd == "xy_exposure":
                return dict(job.exposure(), ok=True)
            if cmd == "xy_photo":
                if job.error:
                    return {"ok": False, "error": job.error}
                r = self.photo(req)
                if r["ok"]:
                    if req["kind"] == "test":
                        job.test(req["exposure"], req["i"], r["file"])
                    else:
                        job.add(req["row"], req["kind"], req["i"], r["file"])
                    r = {"ok": True, "waiting": job.waiting()}
                return r
            return self._xy_finish(xc, job)
        except ValueError as e:
            return {"ok": False, "error": str(e)}

    def _xy_finish(self, xc, job):
        self.xy = None
        results = job.finish()
        d = os.path.join(self.data_dir, "xycheck")
        os.makedirs(d, exist_ok=True)
        prevs = {}
        for name in sorted(os.listdir(d), reverse=True):
            if not re.match(r"xy-\d{8}-\d{6}\.json\Z", name) \
                    or len(prevs) == len(results):
                continue
            try:
                with open(os.path.join(d, name)) as f:
                    old = json.load(f)
                for p in old["results"]:
                    for r in results:
                        if r["motor"] == p["motor"] and p["ok"] \
                                and r["motor"] not in prevs:
                            p = dict(p, date=old["date"])
                            r["before"] = xc.compare(r, p)
                            if r["before"]:
                                prevs[r["motor"]] = p
            except (OSError, ValueError, KeyError, TypeError) as e:
                print("XY check: %s not used (%s)" % (name, e), flush=True)
        now = time.localtime()
        run = {"date": time.strftime("%Y-%m-%d %H:%M", now),
               "results": results}
        base = os.path.join(d, time.strftime("xy-%Y%m%d-%H%M%S", now))
        write_atomic(base + ".json", json.dumps(run).encode())
        write_atomic(base + ".html", xc.page(run, prevs).encode())
        self._xy_clean()
        return {"ok": True, "json": base + ".json", "html": base + ".html",
                "lines": [xc.line(r) for r in results],
                "results": [dict((k, v) for k, v in r.items()
                                 if k not in ("belt", "v", "w"))
                            for r in results]}

    def offset_cam(self, req):
        """LIDAR_OFFSET_CALIBRATE's camera part: the cross and the laser line
        in the pictures taken at each height -> offsets."""
        import lidar_camera as cam
        d = os.path.join(self.data_dir, "photos", str(req["job"]))
        per_z, intr = [], None
        for p in req["photos"]:
            imgs = []
            for kind in ("light", "laser"):
                safe_name(p[kind], "photo")
                with open(os.path.join(d, p[kind] + ".jpg"), "rb") as f:
                    imgs.append(cam.load_gray(f.read()))
                with open(os.path.join(d, p[kind] + ".json")) as f:
                    intr = json.load(f).get("intr") or intr
            per_z.append({"z": p["z"], "nozzle": p["nozzle"],
                          "cross": cam.cross_from_photos(*imgs)})
        if not intr:
            return {"ok": False, "error": "no camera intrinsics with the photos"}
        res = cam.offset_from_crosses(per_z, req["test"], intr[2],
                                      req.get("ref_z", 3.0))
        res["crosses"] = [p["cross"] for p in per_z]
        res["ok_cam"] = res.pop("ok")
        return dict(res, ok=True)

    def _raw_rows(self, name):
        """A saved scan's raw rows: (header, {y: points (N, 3) um})."""
        import numpy as np
        rows = {}
        with open(os.path.join(self.data_dir, name + ".raw.jsonl")) as f:
            hdr = json.loads(f.readline())
            for line in f:
                r = json.loads(line)
                caps = [np.array(c, float) for c in r.get("caps", []) if c]
                if caps:
                    rows[r["y"]] = np.concatenate(caps)
        return hdr, rows

    def pf_analyze(self, req):
        """LIDAR_PA_FLOW_CALIBRATE's analysis: PA from the photos at the
        speed changes and/or the LiDAR strips over the PA lines (pas = every
        method's result, pa = the one to save, None for the benchmark),
        flow from the bands (camera photos and/or the bare
        and printed LiDAR strips, lidar_bands.py). flows = every method's
        result; flow = the one to save (None for the benchmark: the user
        chooses)."""
        import numpy as np
        import lidar_camera as cam
        test, job = req["test"], str(req["job"])
        for ph in test.get("photos") or []:
            safe_name(ph["name"], "photo")
        for st in test.get("strips") or []:
            safe_name(st["name"], "strip")
        d = os.path.join(self.data_dir, "photos", job)

        def photos(names):
            out = []
            for ph in test["photos"]:
                fn = os.path.join(d, ph["name"] + ".jpg")
                if ph["name"] in names and os.path.exists(fn):
                    with open(fn, "rb") as f:
                        out.append({"img": cam.load_gray(f.read()),
                                    "x": ph["x"], "y": ph["y"],
                                    "name": ph["name"]})
            return out
        pa, method, contrast, pas, pmode = None, "none", None, {}, None
        if "pa" in test:
            pmode = test["pa"].get("method", "ir")
            if pmode in ("ir", "both"):
                tp = photos(["T%d" % (i + 1)
                             for i in range(len(test["photos"]))])
                pa_xs = [test["pa"]["x0"] + i * test["pa"]["pitch"]
                         for i in range(len(test["pa"]["pa"]))]
                con = [cam.line_contrast(p["img"], cam.find_lines(
                    p["img"], pa_xs, p["x"])) for p in tp]
                contrast = float(np.median(con)) if con else 0.0
                pas["ir"] = cam.pa_from_widths(tp, test["pa"]) \
                    if tp and contrast >= cam.MIN_CONTRAST else {
                        "ok": False, "reason": "camera contrast too low (%.0f"
                        " grey levels)" % (contrast,), "report": []}
            # the LiDAR PA strips of THIS job only (the K1 says whether it
            # scanned them: t["lidar_pa"])
            have_scans = self._job_scans(job, "pf_pa_base", "pf_pa_scan") \
                and test.get("lidar_pa") is not False
            if pmode in ("lidar", "both") or (
                    have_scans and not pas["ir"].get("ok")):
                pas["lidar"] = self._pa_lidar(test, job)
            if pmode == "ir":
                # camera, else the LiDAR when the bare step scanned (bright
                # plate) and it found the PA
                pa, method = pas["ir"], "camera" if pas["ir"].get("ok") \
                    else "none"
                if not pa.get("ok") and pas.get("lidar", {}).get("ok"):
                    pa, method = dict(pas["lidar"], camera_reason=pa.get(
                        "reason")), "lidar"
            elif pmode == "lidar":
                pa = pas["lidar"]
                method = "lidar" if pa.get("ok") else "none"
        flows, flow, fmethod = {}, None, None
        if "flow" in test:
            fmethod = test["flow"].get("method", "ir")
            if fmethod in ("ir", "both"):
                flows["ir"] = self._bands_camera(test, photos)
            if fmethod in ("lidar", "both"):
                flows["lidar"] = self._bands_lidar(test, job)
            if fmethod != "both":
                flow = flows[fmethod]
        res = {"pa": pa, "pa_method": method, "pas": pas, "pa_mode": pmode,
               "flow": flow, "flows": flows,
               "flow_method": fmethod, "contrast": None if contrast is None
               else round(contrast, 1), "job": job}
        base = os.path.join(self.data_dir, "pf-%s" % (job,))
        with open(base + ".json", "w") as f:
            json.dump(res, f)
        with open(base + ".html", "w") as f:
            f.write(pf_html(res, test, job))
        res.update(ok=True, html=base + ".html")
        return res

    def _job_scans(self, job, *names):
        """Every named scan is here, ended, and from calibration job `job`
        (the job id it was begun with, else begun since this job's
        pf_plan)."""
        for n in names:
            s = self.scans.get(n)
            if s is None or s.get("raw") is not None:
                return False
            if s.get("job") is not None:
                if str(s["job"]) != job:
                    return False
            elif s.get("gen") != self.pf_gen:
                return False
        return True

    def _pa_lidar(self, test, job):
        """PA from the bare and printed LiDAR strips over the PA lines."""
        if not self._job_scans(job, "pf_pa_base", "pf_pa_scan"):
            return {"ok": False, "reason": "LiDAR PA strips of this job"
                    " missing", "report": []}
        lr = self.handle({"cmd": "pa_analyze", "base": "pf_pa_base",
                          "scan": "pf_pa_scan", "test": test["pa"]})
        if not lr.get("ok"):
            return {"ok": False, "reason": lr.get("error"), "report": []}
        return lr["result"]

    BAND_MIN_MEDIAN = 10.0     # grey levels: darker band photos aren't judged

    def _bands_camera(self, test, photos):
        import lidar_bands as lb
        bands = test["flow"]["bands"]
        got = dict((p["name"], p) for p in photos([b["name"] for b in bands]))
        if len(got) < len(bands):
            return {"ok": False, "reason": "band photos missing (%d of %d)" % (
                len(got), len(bands)), "report": []}
        out = []
        for b in bands:
            m = lb.band_metrics(got[b["name"]]["img"])
            if m["median"] < self.BAND_MIN_MEDIAN:
                return {"ok": False, "reason": "band photo %s too dark (median"
                        " %.0f)" % (b["name"], m["median"]), "report": []}
            out.append(dict(((k, round(v, 3)) for k, v in m.items()),
                            flow=b["flow"]))
        return lb.pick_camera(out)

    def _raw_job(self, name):
        """The calibration job in a raw file's header (None: none written,
        an old file), without reading the rows. OSError/ValueError when
        the file is missing or unreadable."""
        with open(os.path.join(self.data_dir, name + ".raw.jsonl")) as f:
            hdr = json.loads(f.readline())
        if not isinstance(hdr, dict):
            raise ValueError("bad header")
        return hdr.get("job")

    def _bands_lidar(self, test, job):
        if not self.raw_files:
            # --profile printer keeps no raw captures
            return {"ok": False, "reason": "flow check needs a helper"
                    " computer (raw captures)", "report": []}
        import lidar_bands as lb
        out = []
        for st, b in zip(test["strips"], test["flow"]["bands"]):
            stale = [n for n in (st["name"], st["name"] + "_after")
                     if n in self.scans and not self._job_scans(job, n)]
            if stale:
                return {"ok": False, "reason": "LiDAR scan %s is from another"
                        " job" % (stale[0],), "report": []}
            try:
                # the files on disk too: tied to this job (L12; the scans
                # in memory may be gone, e.g. after a service restart)
                for n in (st["name"], st["name"] + "_after"):
                    hj = self._raw_job(n)
                    if hj is None or str(hj) != job:
                        return {"ok": False, "reason": "LiDAR scan %s is from"
                                " another job" % (n,), "report": []}
                hdr, before = self._raw_rows(st["name"])
                _, after = self._raw_rows(st["name"] + "_after")
            except (OSError, ValueError):
                return {"ok": False, "reason": "LiDAR scan of band %s missing"
                        % (b["name"],), "report": []}
            m = lb.lidar_band_metrics(before, after, hdr.get("x", st["x"]),
                                      hdr.get("x_dir", -1.0), b)
            out.append(dict(m, flow=b["flow"]))
        return lb.pick_lidar(out)

    def save_mesh(self, req, res):
        # the last mesh, and every mesh with a time stamp in meshes/: same
        # grid and coordinates as Klipper's (mesh xs/ys, rows = Y), so later
        # checks (first layer scans) can line up with it
        res = dict(res, request={k: v for k, v in req.items()
                                 if k not in ("cmd", "touches")})
        with open(os.path.join(self.data_dir, "mesh_result.json"), "w") as f:
            json.dump(res, f)
        d = os.path.join(self.data_dir, "meshes")
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "mesh-%s.json" % (
                time.strftime("%Y%m%d-%H%M%S"),)), "w") as f:
            json.dump(res, f)
        self.trim()

    def save_moving(self, name, s, keep=20):
        """A small replay file per moving scan (meshes/moving-<stamp>.json):
        per frame where it was put, how far it moved, which way, when it
        arrived and the height at the line centre; the newest `keep`."""
        d = os.path.join(self.data_dir, "meshes")
        os.makedirs(d, exist_ok=True)
        hs = lidar.strip_column(s["rows"])
        fr = [[round(p[0], 3), round(p[1], 3), m[0], m[1], t,
               None if h != h else round(h, 5)]
              for p, m, t, h in zip(s["path"], s["moves"],
                                    s.get("times") or [None] * len(hs), hs)]
        stamp = time.strftime("%Y%m%d-%H%M%S")
        with open(os.path.join(d, "moving-%s.json" % (stamp,)), "w") as f:
            json.dump({"name": name, "time": stamp, "z": s.get("z"),
                       "fields": ["x", "y", "span", "dir", "t", "h"],
                       "frames": fr}, f)
        old = sorted(n for n in os.listdir(d) if n.startswith("moving-"))
        for n in old[:-keep]:
            os.remove(os.path.join(d, n))
        self.trim()

    def save(self, name, s):
        # same compact format as lidar.py writes on the printer
        with open(os.path.join(self.data_dir, name + ".json"), "w") as f:
            json.dump({"x": s["x"], "z": s["z"], "x_dir": s["x_dir"],
                       "ys": s["ys"], "path": s.get("path"),
                       "bin": lidar.BIN,
                       "bin_min": lidar.BIN_MIN,
                       "rows": [[int(v * 1000) if v == v else -1 for v in r]
                                for r in s["rows"]]}, f)
        self.trim()


def _bilinear(m, x, y):
    xs, ys, z = m["xs"], m["ys"], m["matrix"]
    if not (xs[0] <= x <= xs[-1] and ys[0] <= y <= ys[-1]):
        return None
    i = min(max(int((x - xs[0]) / (xs[-1] - xs[0]) * (len(xs) - 1)), 0),
            len(xs) - 2)
    j = min(max(int((y - ys[0]) / (ys[-1] - ys[0]) * (len(ys) - 1)), 0),
            len(ys) - 2)
    tx = (x - xs[i]) / (xs[i + 1] - xs[i])
    ty = (y - ys[j]) / (ys[j + 1] - ys[j])
    a = z[j][i] + (z[j][i + 1] - z[j][i]) * tx
    b = z[j + 1][i] + (z[j + 1][i + 1] - z[j + 1][i]) * tx
    return a + (b - a) * ty


def _heat_svg(vals, x0, y0, step, lim, title, dots=()):
    """Small SVG heat map: vals[j][i] (mm or None) on a step grid from
    (x0, y0), blue low / red high, +-lim; dots (x, y, mm) as circles."""
    px = 2.0 / step * 5
    ny, nx = len(vals), len(vals[0]) if vals else 0
    w, h = nx * step * px / 5, ny * step * px / 5
    out = ['<figure><svg width="%d" height="%d" viewBox="0 0 %d %d">' % (
        w, h, w, h)]

    def col(v):
        t = max(-1.0, min(1.0, v / lim))
        r = int(255 * (1 if t > 0 else 1 + t))
        b = int(255 * (1 if t < 0 else 1 - t))
        g = int(255 * (1 - abs(t)))
        return "rgb(%d,%d,%d)" % (r, g, b)
    cw = step * px / 5
    for j, row in enumerate(vals):
        for i, v in enumerate(row):
            if v is not None:
                out.append('<rect x="%.1f" y="%.1f" width="%.1f" height='
                           '"%.1f" fill="%s"><title>%.0f um</title></rect>'
                           % (i * cw, h - (j + 1) * cw, cw + 0.5, cw + 0.5,
                              col(v), v * 1000))
    for x, y, v in dots:
        out.append('<circle cx="%.1f" cy="%.1f" r="4" fill="%s" stroke='
                   '"black"><title>%.0f um</title></circle>' % (
                       (x - x0) / step * cw + cw / 2,
                       h - ((y - y0) / step * cw + cw / 2), col(v), v * 1000))
    out.append('</svg><figcaption>%s</figcaption></figure>' % (title,))
    return "".join(out)


def write_atomic(path, data, mode=0o644):
    """data (bytes) to path through path.tmp and os.replace, the file
    with this mode (whatever the umask)."""
    tmp = path + ".tmp"
    try:
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, mode)
        with os.fdopen(fd, "wb") as f:
            os.fchmod(f.fileno(), mode)
            f.write(data)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read_jsonl(path, limit):
    """The JSON object lines of path (the newest `limit`), unreadable
    lines skipped; [] without the file."""
    out = []
    try:
        with open(path) as f:
            for line in f:
                try:
                    rec = json.loads(line)
                except ValueError:
                    continue
                if isinstance(rec, dict):
                    out.append(rec)
    except OSError:
        return []
    return out[-limit:]


def trend_mesh(m, max_points=100):
    """A mesh for the trend page, checked: {"xs", "ys", "matrix"} with
    xs, ys of 1..max_points finite numbers and matrix len(ys) rows of
    len(xs) numbers or None; None when it is not one."""
    if not isinstance(m, dict):
        return None
    xs, ys, mat = m.get("xs"), m.get("ys"), m.get("matrix")
    if not all(isinstance(a, list) and 1 <= len(a) <= max_points
               and all(_finite(v) for v in a) for a in (xs, ys)):
        return None
    if not isinstance(mat, list) or len(mat) != len(ys) or not all(
            isinstance(r, list) and len(r) == len(xs) and all(
                v is None or _finite(v) for v in r) for r in mat):
        return None
    return {"xs": [float(v) for v in xs], "ys": [float(v) for v in ys],
            "matrix": [[None if v is None else float(v) for v in r]
                       for r in mat]}


def _finite(v):
    """A JSON number (not a bool), finite."""
    return isinstance(v, (int, float)) and not isinstance(v, bool) \
        and math.isfinite(v)


def plate_groups(row):
    """A frame's profile as 1 mm heights (-distance; None = not seen): the
    0.5 mm groups of lidar.group_row without its spike filter, in pairs
    (the mean of the seen ones)."""
    g = lidar.group_row(row, spike=None)
    out = []
    for j in range(0, len(g) - 1, 2):
        v = [d for d in (g[j], g[j + 1]) if d == d]
        out.append(-sum(v) / len(v) if v else None)
    return out


def plate_scan_debris(s, threshold):
    """lidar_checks.plate_debris on one ended scan, in bed coordinates:
    [(x, y, residual)]. A strip scan is one call (rows at the frames' Y, the
    groups along X); a path scan one call per column (frames grouped by
    their rounded X)."""
    x_dir = float(s.get("x_dir", -1.0))
    off = lidar.BIN_MIN + 0.5     # the first 1 mm group's centre
    cols = {}
    if s.get("path"):
        for (px, py), r in zip(s["path"], s["rows"]):
            cols.setdefault(round(px), []).append((py, px, r))
    else:
        cols[0] = [(y, s["x"], r) for y, r in zip(s["ys"], s["rows"])]
    out = []
    for frames in cols.values():
        rows = [(fy, fx + x_dir * off, x_dir * 1.0, plate_groups(r))
                for fy, fx, r in frames]
        for fy, gx, res in plate_debris(rows, threshold, tick=lidar._tick):
            out.append((gx, fy, res))
        del rows
    return out


def corrmap_load(data_dir):
    """firstlayer/corrmap.json as v2 (lidar_checks.corrmap_migrate), an
    empty map when there is none."""
    try:
        with open(os.path.join(data_dir, "firstlayer", "corrmap.json")) as f:
            doc = json.load(f)
    except (OSError, ValueError):
        doc = None
    return corrmap_migrate(doc)


def corrmap_fold(cm, coarse, plate):
    """One print's coarse residuals ([cell centre x, y (mm), mm, points])
    into plate's cells of the v2 map cm: per cell a running mean over the
    prints, newest weighted 0.3, and the count of prints."""
    cell = float(cm.get("cell") or 10.0)
    cells = cm["plates"].setdefault(plate, {})
    for x, y, v, n in coarse:
        k = "%d,%d" % (int(math.floor(x / cell)), int(math.floor(y / cell)))
        old = cells.get(k)
        cells[k] = [round(v if old is None else
                          0.7 * old[0] + 0.3 * v, 4),
                    1 if old is None else old[1] + 1]
    return cm


def fl_report(data_dir, fid, plan, fl, meta):
    """Analyse a first-layer check, keep it (firstlayer/fl-<id>.json and
    .html, history.jsonl) and fold its residuals into the learned
    correction map of its plate (corrmap.json, v2: per plate; applied to
    LiDAR meshes by lidar.py when First_Layer_Learn is on)."""
    xs = sorted(set(fl["before"]) & set(fl["after"]))
    ys = sorted(set(y for x in xs for y in fl["before"][x])
                & set(y for x in xs for y in fl["after"][x]))
    nan = [NAN] * lidar.NGROUPS
    before = dict((x, [fl["before"][x].get(y, nan) for y in ys]) for x in xs)
    after = dict((x, [fl["after"][x].get(y, nan) for y in ys]) for x in xs)
    plan = dict(plan, strips=xs, ys=ys)
    res, tmap = lidar.fl_analyze(plan, before, after)
    d = os.path.join(data_dir, "firstlayer")
    os.makedirs(d, exist_ok=True)
    rec = dict(meta, id=fid, height=plan["height"],
               objects=[o.get("name") for o in plan["objects"]],
               result=dict((k, v) for k, v in res.items() if k != "coarse"))
    with open(os.path.join(d, "history.jsonl"), "a") as f:
        f.write(json.dumps(rec) + "\n")
    if not res.get("ok"):
        return res
    with open(os.path.join(d, "fl-%s.json" % (fid,)), "w") as f:
        json.dump({"meta": meta, "plan": plan, "result": res,
                   "map": tmap}, f)
    html = os.path.join(d, "fl-%s.html" % (fid,))
    with open(html, "w") as f:
        f.write(fl_html(meta, plan, res, tmap))
    # learned correction map, per plate: per 10mm cell a running
    # mean of (thickness - median) over the prints, newest weighted 0.3.
    # When this print's mesh had the map taken off (meta corrmap_applied),
    # what was measured is the error left after it: the map as applied
    # (corrmap_grid, unchanged since the mesh) is added back first,
    # otherwise the map settles at half the error
    plate = str(meta.get("plate") or "unknown")
    cm = corrmap_load(data_dir)
    coarse = res["coarse"]
    if meta.get("corrmap_applied") is True:
        cell = float(cm.get("cell") or 10.0)
        grid = corrmap_grid(cm["plates"].get(plate))
        coarse = [(x, y, v + corrmap_at(grid, x, y, cell), n)
                  for x, y, v, n in coarse]
    cm = corrmap_fold(cm, coarse, plate)
    cm["updated"] = meta.get("time")
    cf = os.path.join(d, "corrmap.json")
    with open(cf + ".tmp", "w") as f:
        json.dump(cm, f)
    os.replace(cf + ".tmp", cf)
    res["html"] = html
    return res


def fl_html(meta, plan, res, tmap):
    """First-layer check page: numbers and the thickness map (2mm cells,
    thickness - sliced height, +-0.1mm; the bare plate shows dark blue)."""
    h0 = plan["height"]
    # tilt (or one axis of it) is None when it can't be fitted (one row /
    # one column of cells)
    tl = res.get("tilt_um_per_100mm") or (None, None)
    tilt = "X %s, Y %s um/100mm" % tuple(
        "n/a" if v is None else "%+.0f" % v for v in tuple(tl)[:2])
    pl = (res.get("drift") or {}).get("plane")
    drift = "n/a" if not pl or pl[0] is None else "%+.0f um" % (
        pl[0] * 1000.0,)
    t = tmap["t"]
    k = max(1, int(round(plan.get("step", 2.0) / tmap["dx"])))
    vals = []
    for row in t:
        out = []
        for i in range(0, len(row) - k + 1, k):
            v = [c for c in row[i:i + k] if c is not None]
            out.append(sum(v) / len(v) / 1000.0 - h0 if v else None)
        vals.append(out)
    step = tmap["dx"] * k
    rows = "".join(
        "<tr><td>%s</td><td>%s</td><td>%d</td><td>%s</td><td>%s</td></tr>"
        % (o["name"], "n/a" if o.get("median") is None else
           "%.3f" % o["median"], o["cells"],
           "n/a" if o.get("coverage") is None else
           "%.0f %%" % (o["coverage"] * 100.0),
           o.get("verdict") or "n/a") for o in res["objects"])
    return ("<!doctype html><meta charset='utf-8'><title>First layer %s"
            "</title><body style='font:14px sans-serif;max-width:900px;"
            "margin:20px auto'><h2>First layer: %.3f mm measured, %.3f mm"
            " sliced (%+.3f)</h2><p>%s, %s, %s. p05-p95 %.3f-%.3f mm over"
            " %.0f mm&sup2;; thickness tilt %s;"
            " plate drift between the scans %s.</p><table border=1"
            " cellpadding=4><tr><th>object</th><th>median mm</th><th>cells"
            "</th><th>coverage</th><th>verdict</th></tr>%s</table>%s</body>" % (
                meta.get("time", ""), res["median"], h0, res["error"],
                meta.get("file") or "", meta.get("filament_name")
                or meta.get("filament") or "", meta.get("time", ""),
                res["p05"], res["p95"], res["area_mm2"], tilt, drift, rows,
                _heat_svg(vals, tmap["x0"], plan["ys"][0], step, 0.1,
                          "thickness - %.2f mm (red thicker, blue thinner;"
                          " bare plate dark blue)" % (h0,))))


def pf_html(res, test, job):
    """LIDAR_PA_FLOW_CALIBRATE report: results, the PA scores against PA
    (inline SVG), per flow method the bands, links to the photos."""
    pas, flows = res.get("pas") or {}, res.get("flows") or {}
    pa = res.get("pa") or pas.get("ir") or pas.get("lidar")
    svg, rows = "", []
    sc = [(p, s) for p, s in zip(test["pa"]["pa"], pa.get("scores") or [])
          if s is not None] if pa else []
    if sc:
        lo, hi = min(s for p, s in sc), max(s for p, s in sc)
        span = (hi - lo) or 1.0
        p0, p1 = test["pa"]["pa"][0], test["pa"]["pa"][-1]
        X = lambda p: 20 + 360 * (p - p0) / ((p1 - p0) or 1.0)
        Y = lambda s: 180 - 160 * (s - lo) / span
        pts = "".join('<circle cx="%.1f" cy="%.1f" r="4"/>' % (X(p), Y(s))
                      for p, s in sc)
        zero = '<line x1="20" x2="380" y1="%.1f" y2="%.1f" stroke="#888"/>' % (
            Y(0), Y(0)) if lo <= 0 <= hi else ""
        svg = ('<h3>PA score per line (zero crossing = PA)</h3><svg width='
               '"400" height="200" style="background:#fff">%s%s</svg>' % (
                   zero, pts))
    head = []
    names = {"ir": "camera", "lidar": "LiDAR"}
    for m, p in sorted(pas.items()):
        head.append("<h2>PA (%s) %s</h2>" % (
            names[m], "%.4f" % p["pa"] if p.get("ok") else "not measured: %s"
            % p.get("reason")))
        rows += p.get("report") or []
    if res.get("pa_mode") and res["pa_mode"] != "both":
        head.append("<p>PA used: %s</p>" % (res["pa_method"],))
    for m, fl in sorted(flows.items()):
        head.append("<h2>Flow (%s) %s</h2>" % (
            names[m], "%.0f %% (f %.4f)" % (fl["flow"] * 100, fl["f"])
            if fl.get("ok") else "not picked: %s" % (fl.get("reason"),)))
        rows += fl.get("report") or []
    if "both" in (res.get("flow_method"), res.get("pa_mode")):
        head.append("<p>Benchmark: nothing saved. LIDAR_PA_SAVE /"
                    " LIDAR_FLOW_SAVE METHOD=IR or METHOD=LIDAR saves the one"
                    " you trust.</p>")
    pics = "".join('<a href="photos/%s/%s.jpg">%s</a> ' % (job, p["name"],
                                                         p["name"])
                   for p in test["photos"])
    return ("<!doctype html><meta charset=utf-8><title>LiDAR calibration %s"
            "</title><body style='font-family:sans-serif'>%s%s%s"
            "<h3>Details</h3>%s<h3>Photos</h3>%s</body>" % (
                job, "".join(head), "<p>camera contrast %.0f grey levels</p>"
                % res["contrast"] if res.get("contrast") is not None else "",
                svg, "".join("<div><code>%s</code></div>" % (l,)
                             for l in rows), pics))


def benchmark_html(run):
    """MESH_BENCHMARK report: a table and per method the difference to the
    reference mesh (+-50 um), the nozzle touches as dots."""
    rows = []
    for m in run["methods"]:
        def f(st, k):
            return "%.1f" % (st[k] * 1000) if st and k in st else "-"
        rows.append("<tr><td>%s</td><td>%.0f s</td><td>%dx%d</td>"
                    "<td>%s</td><td>%s</td><td>%s</td><td>%s</td>"
                    "<td>%s</td><td>%s</td></tr>" % (
                        m["name"], m.get("time", 0), len(m["xs"]),
                        len(m["ys"]), f(m.get("vs_nozzle"), "rms"),
                        f(m.get("vs_nozzle"), "max"),
                        f(m.get("vs_nozzle"), "rms_plane"),
                        f(m.get("vs_probe"), "rms"),
                        f(m.get("repeat"), "rms"), m.get("note", "")))
    ref = next((m for m in run["methods"] if m["name"] == run.get("ref")),
               None)
    maps = []
    step = 10.0
    for m in run["methods"]:
        x0, x1 = m["xs"][0], m["xs"][-1]
        y0, y1 = m["ys"][0], m["ys"][-1]
        gx = [x0 + step * i for i in range(int((x1 - x0) / step) + 1)]
        gy = [y0 + step * j for j in range(int((y1 - y0) / step) + 1)]
        vals = []
        for y in gy:
            row = []
            for x in gx:
                a = _bilinear(m, x, y)
                b = _bilinear(ref, x, y) if ref and ref is not m else 0.0
                row.append(None if a is None or b is None else a - b)
            vals.append(row)
        flat = [v for r in vals for v in r if v is not None]
        mu = sum(flat) / len(flat) if flat else 0.0
        vals = [[None if v is None else v - mu for v in r] for r in vals]
        dots = [(t[0], t[1], t[2]) for t in m.get("touch_res", [])]
        maps.append(_heat_svg(vals, x0, y0, step, 0.05, "%s %s" % (
            m["name"], "- " + ref["name"] if ref and ref is not m
            else "(own shape)"), dots))
    return """<!doctype html><html><head><meta charset="utf-8">
<title>Mesh benchmark %s</title><style>
body{font-family:sans-serif;margin:16px;background:#fff;color:#111}
table{border-collapse:collapse}td,th{border:1px solid #ccc;padding:3px 8px;
text-align:right}td:first-child,td:last-child{text-align:left}
figure{display:inline-block;margin:8px}figcaption{font-size:12px}
</style></head><body><h1>Mesh benchmark %s</h1><p>%s</p>
<table><tr><th>method</th><th>time</th><th>grid</th><th>rms vs nozzle um</th>
<th>max</th><th>rms -plane</th><th>rms vs probe</th><th>repeat rms</th>
<th>note</th></tr>%s</table>
<p>Maps: method minus %s, +-50 um (blue low, red high); dots: nozzle
touches minus the method (held out).</p>%s</body></html>""" % (
        run.get("stamp"), run.get("stamp"), run.get("summary", ""),
        "".join(rows), ref["name"] if ref else "-", "".join(maps))


def fill_rows(frames, y0, y1, step):
    """(row, profile) frames -> one profile per grid row; a row without a
    frame is interpolated from its neighbours."""
    n = int(round(abs(y1 - y0) / step))
    d = step if y1 >= y0 else -step
    ys = [round(y0 + i * d, 4) for i in range(n + 1)]
    nan = float("nan")
    by_row = {}
    for r, prof in frames:
        by_row.setdefault(r, []).append(prof)
    have = sorted(by_row)
    rows = []
    for i in range(len(ys)):
        if i in by_row:
            ps = by_row[i]
            rows.append([sum(v) / len(v) if all(x == x for x in v) else nan
                         for v in zip(*ps)])
            continue
        lo = max([r for r in have if r < i], default=None)
        hi = min([r for r in have if r > i], default=None)
        if lo is None or hi is None:
            rows.append([nan] * lidar.NBINS)
            continue
        w = (i - lo) / (hi - lo)
        a, b = by_row[lo][0], by_row[hi][0]
        rows.append([p + (q - p) * w for p, q in zip(a, b)])
    return ys, rows


# a request line longer than this (no newline yet) is refused
LINE_LIMIT = 4 * 1024 * 1024


class LineTooLong(ValueError):
    pass


def iter_lines(rfile, limit=None):
    """The lines of rfile (bytes, newline kept; the last one may have
    none); LineTooLong after more than limit (LINE_LIMIT) bytes without a
    newline, so one request can't take the helper's memory."""
    if limit is None:
        limit = LINE_LIMIT
    while True:
        line = rfile.readline(limit + 1)
        if not line:
            return
        if len(line) > limit and not line.endswith(b"\n"):
            raise LineTooLong("request line over %d bytes" % (limit,))
        yield line


FRAME_LINE = re.compile(rb'\s*\{\s*"cmd"\s*:\s*"frame"')
FRAME_NAME = re.compile(rb'"name"\s*:\s*"([^"\\]{0,128})"')


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        # deny by default: only --allow addresses (None = --allow-any)
        allow = self.server.allow
        if allow is not None and self.client_address[0] not in allow:
            return
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        svc = self.server.svc
        try:
            try:
                for line in iter_lines(self.rfile):
                    if not line.strip():
                        continue
                    rep = self.one(svc, line)
                    if rep is None:      # frames get no reply
                        continue
                    self.wfile.write((json.dumps(rep) + "\n").encode())
                    self.wfile.flush()
            except LineTooLong:
                # the rest of the line can't be told from the next request:
                # answer once and drop the connection
                print("connection from %s: request line over %d bytes"
                      % (self.client_address[0], LINE_LIMIT), flush=True)
                self.wfile.write((json.dumps(
                    {"ok": False, "error": "request line over 4 MB"})
                    + "\n").encode())
                self.wfile.flush()
        except OSError as e:         # the K1 went away mid-reply
            print("connection from %s: %s" % (self.client_address[0], e),
                  flush=True)

    @staticmethod
    def one(svc, line):
        """One request line -> the reply, or None for a frame. Frames are
        fire-and-forget (the K1 never reads a reply to one): a frame that
        fails, even one that isn't valid JSON, is logged and counted on its
        scan, never answered (an answer would shift every later reply)."""
        try:
            req = json.loads(line)
        except ValueError as e:
            if FRAME_LINE.match(line):
                m = FRAME_NAME.search(line[:300])
                with svc.lock:
                    svc.bad_frame(m.group(1).decode(errors="replace")
                                  if m else None, "%s: %s" % (
                                      type(e).__name__, e))
                return None
            return {"ok": False, "error": "%s: %s" % (type(e).__name__, e)}
        is_frame = isinstance(req, dict) and req.get("cmd") == "frame"
        try:
            if not isinstance(req, dict):
                raise ValueError("request is not a JSON object")
            with svc.lock:
                rep = svc.handle(req)
        except Exception as e:       # report, keep serving
            if is_frame:
                with svc.lock:
                    svc.bad_frame(req.get("name"), "%s: %s" % (
                        type(e).__name__, e))
                return None
            rep = {"ok": False, "error": "%s: %s" % (type(e).__name__, e)}
        return None if is_frame else rep


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def build_parser():
    ap = argparse.ArgumentParser()
    drv = ap.add_mutually_exclusive_group(required=True)
    drv.add_argument("--printer",
                     help="host:port of lidar-bridge.py on the printer")
    drv.add_argument("--socket",
                     help="the driver's unix socket, when it runs on this"
                          " host (e.g. /tmp/ai_server_uds)")
    ap.add_argument("--listen", default="127.0.0.1:7131")
    ap.add_argument("--data", default="/var/lib/k1-lidar")
    ap.add_argument("--allow", action="append", default=[],
                    help="a client address that may connect (repeatable)")
    ap.add_argument("--allow-any", action="store_true",
                    help="any client may connect")
    ap.add_argument("--profile", choices=("helper", "printer"),
                    default="helper",
                    help="printer: running on the printer itself (6 scans,"
                    " no raw files, data folder <= 200 MB)")
    return ap


def parse_args(argv=None):
    """The command line; --printer or --socket is required, and --allow
    (repeatable) unless --allow-any is given (deny by default, L5)."""
    ap = build_parser()
    a = ap.parse_args(argv)
    if not a.allow and not a.allow_any:
        ap.error("--allow ADDR (repeatable) or --allow-any is required")
    return a


def main(argv=None):
    a = parse_args(argv)
    if a.socket:
        addr = a.socket
    else:
        host, port = a.printer.rsplit(":", 1)
        addr = (host, int(port))
    lhost, lport = a.listen.rsplit(":", 1)
    srv = Server((lhost, int(lport)), Handler)
    srv.svc = Service(Middleware(addr), a.data, a.profile)
    srv.allow = None if a.allow_any else set(a.allow)
    print("k1-lidar service on %s, LiDAR via %s, data in %s, profile %s"
          % (a.listen, a.socket or a.printer, a.data, a.profile), flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
