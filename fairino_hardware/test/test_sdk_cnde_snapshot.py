"""Controlled CNDE frames against the real SDK; isolated loopback, no motion API."""

import argparse
import json
import os
import queue
import socket
import socketserver
import struct
import subprocess
import threading
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path


def frame(kind, payload):
    return (
        b"ZZ"
        + bytes([0, kind])
        + struct.pack("<H", len(payload))
        + payload
        + b"\xa5\xa5"
    )


class Server(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self):
        super().__init__(("127.31.92.4", 20005), Handler)
        self.peer = None
        self.connections = 0
        self.changed = threading.Condition()

    def send(self, tick, joint=37.25, main=0, safety=0, clock=None):
        stamp = datetime(2026, 12, 3, 18, tzinfo=timezone.utc) + timedelta(
            milliseconds=tick
        )
        clock = clock or [
            stamp.year,
            stamp.month,
            stamp.day,
            stamp.hour,
            stamp.minute,
            stamp.second,
            stamp.microsecond // 1000,
        ]
        payload = struct.pack("<B6d7iiB", 1, joint, 0, 0, 0, 0, 0, *clock, main, safety)
        self.peer.sendall(frame(4, payload))


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        buffer = b""
        try:
            while True:
                chunk = self.request.recv(4096)
                if not chunk:
                    return
                buffer += chunk
                while len(buffer) >= 6:
                    length = struct.unpack_from("<H", buffer, 4)[0] + 8
                    if len(buffer) < length:
                        break
                    packet, buffer = buffer[:length], buffer[length:]
                    if packet[3] == 1:
                        assert packet[8:-2] == (
                            b"robot_state,actual_joint_pos,robot_time,main_code,safety_stop0_state"
                        )
                    self.request.sendall(frame(6, b"\x00"))
                    if packet[3] == 2:
                        with self.server.changed:
                            self.server.peer = self.request
                            self.server.connections += 1
                            self.server.changed.notify_all()
        except OSError:
            pass


def exercise(probe, log):
    server = Server()
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    process = subprocess.Popen(
        [str(probe)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
        env={**os.environ, "LD_LIBRARY_PATH": str(probe.resolve().parent)},
    )
    lines = queue.Queue()

    def collect():
        for line in process.stdout:
            log.append(line)
            if line.startswith("RESULT "):
                lines.put(json.loads(line[7:]))

    reader = threading.Thread(target=collect, daemon=True)
    reader.start()

    def result(command=None):
        if command:
            process.stdin.write(command + "\n")
            process.stdin.flush()
        response = lines.get(timeout=4)
        assert response.get("matched", True), response
        return response

    checks = []
    try:
        assert result()["connected"] == 0
        assert result("sample")["rc"] == -16
        checks.append("no initial cached snapshot")
        server.send(1)
        original = result("wait 1 37.25")
        assert result("sample") == original
        checks.append("getter does not advance sequence")
        assert result("mutate") == original, (
            "legacy cache mutation changed control snapshot"
        )
        checks.append("legacy cache mutation isolated")

        server.send(1, main=23, safety=1)
        fault = result("fault 23")
        assert fault["frame"] == original["frame"] and fault["safety"] == 1
        checks.append("equal timestamp exposes fault without freshness")
        time.sleep(0.12)
        assert result("sample")["rc"] == -16
        checks.append("frozen clock expires")

        for tick in range(2, 302):
            server.send(tick, joint=float(tick))
        wrapped = result(f"wait {301 % 256} 301")
        assert wrapped["frame"] == 45
        checks.append("source sequence wraps after 256 valid frames")
        server.send(302, clock=[2026, 257, 3, 18, 0, 0, 302])
        assert result("error -18")["rc"] == -18
        server.send(303)
        assert result("sample")["rc"] == -18
        checks.append("invalid clock latches")

        with server.changed:
            previous_connections = server.connections
            server.peer.shutdown(socket.SHUT_RDWR)
            assert server.changed.wait_for(
                lambda: server.connections > previous_connections, timeout=4
            ), "CNDE did not reconnect with its default reconnect settings"
        server.send(304)
        assert result("sample")["rc"] == -18
        checks.append("automatic reconnect cannot clear clock fault")
        assert result("connect")["connected"] == 0
        server.send(1)
        assert result("wait 1 37.25")["rc"] == 0
        checks.append("explicit connection starts new source epoch")
        server.send(0)
        assert result("error -18")["rc"] == -18
        server.send(2)
        assert result("sample")["rc"] == -18
        checks.append("backward clock latches")
        return checks
    finally:
        if process.poll() is None:
            process.stdin.write("close\n")
            process.stdin.flush()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        reader.join(timeout=1)
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    subprocess.run(["ip", "link", "set", "lo", "up"], check=True)
    args.output.mkdir(parents=True, exist_ok=True)
    log = []
    try:
        checks = exercise(args.probe, log)
        report = {"passed": True, "checks": checks}
    except (AssertionError, OSError, queue.Empty) as error:
        report = {"passed": False, "error": f"{type(error).__name__}: {error}"}
    (args.output / "probe.log").write_text("".join(log))
    (args.output / "results.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
