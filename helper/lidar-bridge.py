#!/usr/bin/env python3
# Forward TCP connections to the LiDAR driver's unix socket (lidar-direct.py,
# /tmp/ai_server_uds), so the k1-lidar service on a helper computer can talk
# to the LiDAR. Only copies bytes; started by lidar-start.sh.
#
# Single-threaded: every send has a timeout (SEND_TIMEOUT) and TCP keepalive
# drops a peer that vanished (helper off Wi-Fi), so a dead peer costs seconds,
# not the ~15 min until TCP gives up on its own.
#
#   lidar-bridge.py [--bind ADDR] PORT ALLOWED_IP [ALLOWED_IP ...]
#
# --bind: the address to listen on, default all. An error from accept() or
# a socket option drops that one connection, never the bridge;
# lidar-start.sh's supervisor loop starts it again if it exits anyway.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import select
import socket
import sys
import time

UDS = "/tmp/ai_server_uds"
SEND_TIMEOUT = 15.0     # s; an ir_photo reply (~150 KB) takes < 2 s on Wi-Fi
USAGE = "usage: lidar-bridge.py [--bind ADDR] PORT ALLOWED_IP [ALLOWED_IP ...]"


def log(msg):
    print("lidar-bridge: %s" % (msg,), file=sys.stderr, flush=True)


def parse_args(argv):
    """(bind, port, allowed) of [--bind ADDR] PORT ALLOWED_IP...; exits 2
    with the usage on a bad command line."""
    argv = list(argv)
    bind = "0.0.0.0"
    if argv and argv[0] == "--bind":
        bind = argv[1] if len(argv) > 1 else ""
        argv = argv[2:]
    try:
        if not bind or len(argv) < 2:
            raise ValueError("arguments")
        port = int(argv[0])
    except ValueError:
        print(USAGE, file=sys.stderr)
        sys.exit(2)
    return bind, port, set(argv[1:])


def accept_one(srv, allowed=None):
    """The next client socket, set up (no delay, keepalive, send timeout),
    or None when accept() or a socket option failed (logged) or the client
    is not in allowed (None: any); a client not returned is closed."""
    try:
        c, addr = srv.accept()
    except OSError as e:
        log("accept: %s" % (e,))
        time.sleep(1.0)     # e.g. EMFILE: don't spin
        return None
    if allowed is not None and addr[0] not in allowed:
        c.close()
        return None
    try:
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError as e:
        log("setsockopt: %s" % (e,))
        c.close()
        return None
    try:
        c.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 60)
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 10)
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 3)
    except (OSError, AttributeError):
        pass
    # recv only runs after select() (never waits); sendall gives up after
    # SEND_TIMEOUT (socket.timeout is an OSError: both closed)
    c.settimeout(SEND_TIMEOUT)
    return c


def close(peer, s):
    p = peer.pop(s, None)
    for x in (s, p):
        if x is not None:
            peer.pop(x, None)
            try:
                x.close()
            except OSError:
                pass


def connect_driver():
    """A socket to the driver, or None."""
    u = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        u.settimeout(SEND_TIMEOUT)
        u.connect(UDS)
    except OSError:
        u.close()
        return None
    return u


def serve_once(srv, allowed, peer):
    r, _, _ = select.select([srv] + list(peer), [], [])
    for s in r:
        if s is srv:
            c = accept_one(srv, allowed)
            if c is None:
                continue
            u = connect_driver()
            if u is None:
                c.close()
                continue
            peer[c], peer[u] = u, c
            continue
        if s not in peer:
            continue
        try:
            d = s.recv(65536)
        except OSError:
            d = b""
        if not d:
            close(peer, s)
            continue
        try:
            peer[s].sendall(d)
        except OSError:
            close(peer, s)


def main(argv):
    bind, port, allowed = parse_args(argv)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((bind, port))
    srv.listen(4)
    peer = {}   # socket -> its partner
    while True:
        try:
            serve_once(srv, allowed, peer)
        except Exception as e:      # the bridge must keep running
            log("unexpected %r" % (e,))
            time.sleep(1.0)


if __name__ == "__main__":
    main(sys.argv[1:])
