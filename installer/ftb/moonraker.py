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
    pass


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
        answer. print_state is None while Klippy can't say."""
        try:
            klippy = self._call("/server/info")["klippy_state"]
        except (MoonrakerError, KeyError, TypeError):
            return None
        state = None
        try:
            answer = self._call("/printer/objects/query?print_stats=state")
            state = answer["status"]["print_stats"]["state"]
        except MoonrakerError as e:
            # an HTTP error is Klippy not ready; anything else, no answer
            if not isinstance(e.__cause__, urllib.error.HTTPError):
                return None
        except (KeyError, TypeError):
            pass
        return {"klippy_state": klippy, "print_state": state}

    def idle(self) -> Optional[bool]:
        """False while a print runs or is paused, None when unknown."""
        status = self.status()
        if status is None:
            return None
        return status["print_state"] not in ("printing", "paused")

    def gcode(self, script, timeout=60) -> List[str]:
        """Run script; the console lines it printed."""
        t0 = time.time()
        self._call("/printer/gcode/script", {"script": script},
                   timeout=timeout)
        store = self._call("/server/gcode_store?count=200")
        # 0.5 s of slack: the store's clock and t0 are read apart
        return [e["message"] for e in store["gcode_store"]
                if e["type"] == "response" and e["time"] >= t0 - 0.5]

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
        return [w["name"]
                for w in self._call("/server/webcams/list")["webcams"]]


def local_ip(peer="10.255.255.255") -> str:
    """This machine's LAN address: the one a packet to peer would leave
    from. Connecting a UDP socket sends nothing."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((peer, 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
