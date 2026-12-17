"""TCP front end. One ROS client at a time; the newest connection wins.

Socket hygiene (a leaked port must never survive a crash):
  * SO_REUSEADDR -> a restart can rebind immediately (no TIME_WAIT lockout)
  * flock() single-instance lock: the kernel drops it when the process dies,
    even on SIGKILL, so it can never go stale (unlike a pid file)
  * SIGINT/SIGTERM/SIGHUP only set an event; all closing happens in `finally`
  * client and listener are always shutdown()+close()d, serial port released
"""

import errno
import fcntl
import ipaddress
import logging
import os
import selectors
import socket
import tempfile
import time

from . import protocol as pr

log = logging.getLogger("so101.net")


class SingleInstance:
    def __init__(self, port):
        self.path = os.path.join(tempfile.gettempdir(), f"so101_server_{port}.lock")
        self.fd = None

    def acquire(self):
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            holder = os.read(self.fd, 32).decode(errors="ignore").strip()
            os.close(self.fd)
            self.fd = None
            raise RuntimeError(
                f"another SO-101 server is already running (pid {holder or '?'}, lock {self.path}). "
                f"Stop it first: kill {holder or '<pid>'}")
        os.ftruncate(self.fd, 0)
        os.write(self.fd, str(os.getpid()).encode())

    def release(self):
        if self.fd is not None:
            try:
                fcntl.flock(self.fd, fcntl.LOCK_UN)
            finally:
                os.close(self.fd)
                self.fd = None


def check_host(host, allow_non_loopback):
    try:
        loop = ipaddress.ip_address(host).is_loopback
    except ValueError:
        loop = host == "localhost"
    if not loop and not allow_non_loopback:
        raise ValueError(
            f"refusing to bind {host!r}: the protocol has no authentication. "
            f"Use 127.0.0.1, or set network.allow_non_loopback: true if you really mean it.")


class BridgeServer:
    def __init__(self, net_cfg, state_rate_hz, controller, stop_event):
        check_host(net_cfg["host"], net_cfg["allow_non_loopback"])
        self.host, self.port = net_cfg["host"], int(net_cfg["port"])
        self.ctl = controller
        self.stop = stop_event
        self.state_period = 1.0 / state_rate_hz
        self.listener = None

    def _listen(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((self.host, self.port))
            s.listen(2)
        except OSError as exc:
            s.close()
            hint = ""
            if exc.errno == errno.EADDRINUSE:
                hint = f" - something is listening on it: run `ss -ltnp | grep {self.port}`"
            raise RuntimeError(f"cannot bind {self.host}:{self.port}: {exc}{hint}") from exc
        s.setblocking(False)
        self.listener = s

    def serve_forever(self):
        self._listen()
        log.info("listening on %s:%d (protocol v2)", self.host, self.port)
        sel = selectors.DefaultSelector()
        sel.register(self.listener, selectors.EVENT_READ)
        conn = None
        try:
            while not self.stop.is_set():
                new = self._wait_for_client(sel)
                if new is None:
                    continue
                conn = new
                conn = self._serve_client(conn, sel)
        finally:
            sel.close()
            self._close(conn)
            self._close(self.listener)
            self.listener = None
            log.info("sockets closed")

    def _wait_for_client(self, sel):
        for key, _ in sel.select(timeout=0.2):
            if key.fileobj is self.listener:
                return self._accept()
        return None

    def _accept(self):
        try:
            conn, addr = self.listener.accept()
        except (BlockingIOError, InterruptedError):
            return None
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.settimeout(0.5)
        log.info("ROS bridge connected from %s:%d", *addr)
        return conn

    def _serve_client(self, conn, sel):
        """Serve `conn`; returns when it drops or is replaced (conn then closed)."""
        self.ctl.client_connected()
        while not self.ctl.outbox.empty():           # drop events queued while nobody listened
            try:
                self.ctl.outbox.get_nowait()
            except Exception:                        # queue.Empty
                break
        sel.register(conn, selectors.EVENT_READ)
        buf = b""
        next_state = 0.0
        try:
            conn.sendall(self.ctl.limits_line().encode())
            while not self.stop.is_set():
                timeout = max(0.0, min(self.state_period, next_state - time.monotonic()))
                for key, _ in sel.select(timeout=timeout):
                    if key.fileobj is self.listener:
                        newer = self._accept()
                        if newer is not None:
                            log.info("newer client replaces the current one")
                            self._drop(conn, sel)
                            self.ctl.client_lost()
                            self.ctl.client_connected()
                            conn = newer
                            sel.register(conn, selectors.EVENT_READ)
                            buf = b""
                            conn.sendall(self.ctl.limits_line().encode())
                    else:
                        data = conn.recv(4096)
                        if not data:
                            raise ConnectionResetError("peer closed")
                        buf += data
                        buf = self._dispatch(buf)
                now = time.monotonic()
                if now >= next_state:
                    next_state = now + self.state_period
                    mode, fault, mask, pos, cur = self.ctl.snapshot()
                    out = pr.format_state(mode, fault, mask, pos, cur)
                    while True:
                        try:
                            out += self.ctl.outbox.get_nowait()
                        except Exception:                      # queue.Empty
                            break
                    conn.sendall(out.encode())
        except (OSError, ConnectionError) as exc:
            log.info("ROS bridge disconnected (%s)", exc)
        finally:
            self._drop(conn, sel)
            self.ctl.client_lost()
        return None

    def _dispatch(self, buf):
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            kind, payload = pr.parse_command(raw.decode("ascii", errors="replace"))
            if kind == "P":
                self.ctl.submit_position(payload)
            elif kind == "V":
                self.ctl.submit_velocity(payload)
            elif kind == "M":
                self.ctl.request_mode(*payload)
            elif kind == "R":
                self.ctl.request_reset(payload)
            else:
                self.ctl.event("warn", f"bad line from ROS: {payload}", key="badline", period=2.0)
        if len(buf) > pr.MAX_LINE:
            log.warning("discarding oversized input")
            buf = b""
        return buf

    @staticmethod
    def _drop(conn, sel):
        try:
            sel.unregister(conn)
        except (KeyError, ValueError):
            pass
        BridgeServer._close(conn)

    @staticmethod
    def _close(sock):
        if sock is None:
            return
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass
