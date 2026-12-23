"""The little of Moonraker's HTTP API the installer needs: is the printer
idle, is Klipper back after a restart, what a read-only command printed, and
the webcam entry."""
import http.client
import json
import socket
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import List, Optional

URL = "http://127.0.0.1:7125"


class MoonrakerError(Exception):
    def __init__(self, message, lines=()):
        super().__init__(message)
        # what a failed script printed before it failed
        self.lines = list(lines)


class Moonraker:
    def __init__(self, url=URL, timeout=5):
        self.url = url.rstrip("/")
        self.timeout = timeout
        # no http_proxy from the environment: Moonraker is local
        self._open = urllib.request.build_opener(
            urllib.request.ProxyHandler({})).open

    def _call(self, path, body=None, method=None, timeout=None):
        """The "result" of one request (a POST when there is a body)."""
        req = urllib.request.Request(self.url + path, method=method)
        if body is not None:
            req.data = json.dumps(body).encode()
            req.add_header("Content-Type", "application/json")
        try:
            with self._open(req, timeout=timeout or self.timeout) as r:
                return json.loads(r.read().decode())["result"]
        except urllib.error.HTTPError as e:
            try:
                message = json.loads(e.read().decode())["error"]["message"]
            except (OSError, ValueError, KeyError, TypeError,
                    http.client.HTTPException):
                message = "HTTP %d from %s" % (e.code, path)
            e.close()
            raise MoonrakerError(message) from e
        except (OSError, ValueError, KeyError, TypeError,
                http.client.HTTPException) as e:
            # refused, timed out, or the answer is not Moonraker's
            raise MoonrakerError("no answer from Moonraker at %s: %s"
                                 % (self.url, e)) from e

    def status(self):
        """{"klippy_state", "print_state"}, None when Moonraker doesn't
        answer. print_state is None when the print_stats query gave none."""
        try:
            klippy = self._call("/server/info")["klippy_state"]
        except (MoonrakerError, KeyError, TypeError):
            return None
        state = None
        try:
            answer = self._call("/printer/objects/query?print_stats=state")
            state = answer["status"]["print_stats"]["state"]
        except (MoonrakerError, KeyError, TypeError):
            pass
        return {"klippy_state": klippy, "print_state": state}

    def idle(self) -> Optional[bool]:
        """False while a print runs or is paused, None when unknown. A
        Klippy that isn't ready prints nothing; a ready one must say."""
        status = self.status()
        if status is None:
            return None
        if status["print_state"] is None and status["klippy_state"] == "ready":
            return None
        return status["print_state"] not in ("printing", "paused")

    def _field(self, path, key, *names):
        """The list result[key] of path, each entry as a tuple of names."""
        result = self._call(path)
        try:
            return [tuple(e[n] for n in names) for e in result[key]]
        except (KeyError, TypeError) as e:
            raise MoonrakerError("unexpected answer from %s%s: %r"
                                 % (self.url, path, e)) from e

    def _console(self):
        return self._field("/server/gcode_store?count=200", "gcode_store",
                           "time", "type", "message")

    def _printed_since(self, before):
        """The responses that came after the last entry of before. It is
        looked up in the store, so no clock of this machine is involved;
        gone from the store, everything there is newer."""
        store = self._console()
        if before and before[-1] in store:
            last = len(store) - 1 - store[::-1].index(before[-1])
            store = store[last + 1:]
        return [message for _, kind, message in store if kind == "response"]

    def gcode(self, script, timeout=60) -> List[str]:
        """Run script; the console lines it printed."""
        before = self._console()
        try:
            self._call("/printer/gcode/script", {"script": script},
                       timeout=timeout)
        except MoonrakerError as e:
            try:
                e.lines = self._printed_since(before)
            except MoonrakerError:
                pass  # the script's error is the one to report
            raise
        return self._printed_since(before)

    def wait_ready(self, timeout=90, interval=1.0) -> bool:
        """Wait for Klippy to be ready, after a restart."""
        end = time.monotonic() + timeout
        while True:
            status = self.status()
            if status and status["klippy_state"] == "ready":
                return True
            if time.monotonic() >= end:
                return False
            time.sleep(interval)

    def wait_restarted(self, timeout=90, interval=1.0, settle=10.0) -> bool:
        """wait_ready() after a restart command: first up to settle seconds
        for the old "ready" to go away, so it isn't taken for the new one. A
        restart too quick to be seen just costs those seconds."""
        end = time.monotonic() + timeout
        seen_by = min(end, time.monotonic() + settle)
        while time.monotonic() < seen_by:
            status = self.status()
            if status is None or status["klippy_state"] != "ready":
                break
            time.sleep(interval)
        return self.wait_ready(max(0, end - time.monotonic()), interval)

    # how long a restarted Moonraker may take to go away (a restart too
    # quick to be seen costs this long)
    RESTART_DOWN = 5.0

    def restart_server(self):
        """Moonraker restarts itself (POST /server/restart): it reads its
        config, freethebeam/moonraker.conf too, only when it starts."""
        self._call("/server/restart", {})

    def wait_up(self, timeout=30, interval=0.5) -> bool:
        """After restart_server(): first up to RESTART_DOWN s for the old
        Moonraker to go away, then until the new one answers and is
        connected to Klippy (its state no longer "disconnected")."""
        end = time.monotonic() + timeout
        gone_by = min(end, time.monotonic() + self.RESTART_DOWN)
        while time.monotonic() < gone_by:
            if self.status() is None:
                break
            time.sleep(interval)
        while True:
            status = self.status()
            if status is not None and \
                    status["klippy_state"] != "disconnected":
                return True
            if time.monotonic() >= end:
                return False
            time.sleep(interval)

    def add_webcam(self, name, url):
        """url is both the stream and the snapshot. An entry of the same
        name is updated."""
        self._call("/server/webcams/item", {
            "name": name, "service": "mjpegstreamer-adaptive",
            "stream_url": url, "snapshot_url": url, "enabled": True})

    def remove_webcam(self, name):
        # by name, deprecated for uid in new Moonraker but still accepted
        self._call("/server/webcams/item?"
                   + urllib.parse.urlencode({"name": name}), method="DELETE")

    def webcams(self) -> List[str]:
        return [name for name, in
                self._field("/server/webcams/list", "webcams", "name")]


def local_ip(peer="10.255.255.255") -> str:
    """This machine's LAN address: the one a packet to peer would leave
    from. Connecting a UDP socket sends nothing."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((peer, 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
