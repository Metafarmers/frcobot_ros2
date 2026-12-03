"""
Real SDK calls against loopback fixtures; never executes robot motion.

Run in `unshare -Urn` with loopback enabled (the SDK also opens port 8080).
State packets are synthetic. These tests do not establish firmware compatibility.
"""

import argparse
import http.server
import json
import os
import socket
import socketserver
import subprocess
import threading
import time
import xmlrpc.client
from pathlib import Path

from test_sdk_udp_transport import CNDE, Instant

IP = "127.31.92.3"


class Threaded(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True


class Command(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.count = 0

    def finish(self):
        with self.server.lock:
            self.server.closed.append(self.client_address[1])
            self.server.closed_at.append(time.monotonic())
        super().finish()

    def log_message(self, *_):
        pass

    def do_POST(self):
        try:
            self.respond()
        except (BrokenPipeError, ConnectionResetError):
            self.close_connection = True

    def respond(self):
        params, method = xmlrpc.client.loads(
            self.rfile.read(int(self.headers["Content-Length"]))
        )
        assert method == "ServoJ"
        with self.server.lock:
            self.server.requests.append(
                {
                    "id": params[7],
                    "joints": params[0],
                    "period": params[4],
                    "peer": self.client_address[1],
                }
            )
        self.count += 1
        mode = self.server.mode
        fault = params[7] == 1
        body = xmlrpc.client.dumps((0,), methodresponse=True).encode()
        if fault and mode == "drop_reply":
            self.close_connection = True
            return
        if fault and mode == "blackhole":
            # Observe the client timeout close promptly; do not use handler
            # completion after a fixed sleep as a proxy for socket lifetime.
            self.request.settimeout(0.5)
            try:
                assert self.request.recv(1) == b"", "unexpected request replay"
            except TimeoutError:
                pass
            self.close_connection = True
            return
        if fault and mode == "bad_xml":
            body = b"not xml"
        if fault and mode == "integer_suffix":
            body = body.replace(b"<int>0</int>", b"<int>0oops</int>")
        if fault and mode == "integer_overflow":
            body = body.replace(b"<int>0</int>", b"<int>4294967296</int>")
        if fault and mode == "truncated_xml":
            body = body.split(b"</value>")[0]
        if fault and mode == "controller_error":
            body = xmlrpc.client.dumps((99,), methodresponse=True).encode()
        closing = mode == "close30" and self.count == 30
        status = 503 if fault and mode == "http_error" else 200
        headers = (
            f"HTTP/1.1 {status} Test\r\nContent-Type: text/xml\r\n"
            f"Content-Length: {len(body)}\r\n"
            f"Connection: {'keep-alive, Close' if closing else 'keep-alive'}\r\n\r\n"
        ).encode()
        if fault and mode == "nul_surplus":
            # Advertise only the XML length; deliver trailing bytes including
            # NUL in the same write so C-string truncation cannot hide them.
            body += b"\x00surplus"
        if fault and mode == "drip_header":
            for byte in headers:
                self.wfile.write(bytes([byte]))
                time.sleep(0.02)
        else:
            self.wfile.write(headers)
        if fault and mode == "partial":
            self.wfile.write(body[:10])
            self.close_connection = True
            return
        if fault and mode == "drip_body":
            for byte in body:
                self.wfile.write(bytes([byte]))
                time.sleep(0.02)
        else:
            self.wfile.write(body)
        self.close_connection = closing or (mode == "idle_close" and params[7] == 0)


CASES = [
    "normal",
    "close30",
    "idle_close",
    "drop_reply",
    "partial",
    "blackhole",
    "drip_header",
    "drip_body",
    "http_error",
    "bad_xml",
    "nul_surplus",
    "integer_suffix",
    "integer_overflow",
    "truncated_xml",
    "controller_error",
    "expired_before_send",
    "expired_after_wait",
]


def run_case(probe, output, mode, legacy=False):
    servers = []
    count = 65 if mode == "close30" else 50 if mode == "normal" else 3
    try:
        for port, handler in [(20003, Command), (20005, CNDE), (8080, Instant)]:
            server = Threaded((IP, port), handler)
            server.connections = 0
            server.stop = threading.Event()
            server.lock = threading.Lock()
            server.requests = []
            server.closed = []
            server.closed_at = []
            server.mode = mode
            servers.append(server)
            threading.Thread(
                target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True
            ).start()
        completed = subprocess.run(
            [str(probe), mode if mode.startswith("expired_") else str(count)],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=12,
            check=False,
            env={**os.environ, "LD_LIBRARY_PATH": str(probe.resolve().parent)},
        )
        requests = list(servers[0].requests)
        closed = list(servers[0].closed)
        closed_at = list(servers[0].closed_at)
    finally:
        for server in servers:
            server.stop.set()
            server.shutdown()
            server.server_close()
    (output / (mode + ".log")).write_text(completed.stdout)
    records = [
        json.loads(line[6:])
        for line in completed.stdout.splitlines()
        if line.startswith("PROBE ")
    ]
    if mode.startswith("expired_"):
        calls = [item for item in records if item["kind"] == "Expired"]
        passed = (
            completed.returncode == 0
            and len(calls) == 1
            and not calls[0]["received"]
            and calls[0]["elapsed_ms"] >= 100
            and not requests
        )
        result = {
            "case": mode,
            "passed": passed,
            "calls": calls,
            "requests": requests,
            "tcp_connections": len(closed),
            "errors": [] if passed else ["expired request was sent or not rejected"],
        }
        (output / (mode + ".json")).write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result), flush=True)
        return result
    calls = [item for item in records if item["kind"] == "ServoJ"]
    peers = len({item["peer"] for item in requests})
    teardown = [item for item in records if item["kind"] == "CloseRPC"]
    expected_connections = (
        count
        if legacy
        else (
            3
            if mode == "close30"
            else 1
            if mode in ("normal", "controller_error")
            else 2
        )
    )
    errors = []
    if completed.returncode != 0 or len(calls) != count:
        errors.append("probe did not complete all API calls")
    if [item["id"] for item in requests] != list(range(count)):
        errors.append("missing, reordered or replayed request")
    for request in requests:
        expected = [request["id"] * 0.001, 0, 0, 0, 0, 0]
        if any(abs(a - b) > 1e-9 for a, b in zip(request["joints"], expected)):
            errors.append("wire target differs from SDK input")
        if abs(request["period"] - 0.02) > 1e-6:
            errors.append("wire command period changed")
    if not {item["peer"] for item in requests}.issubset(closed):
        errors.append("ServoJ connection remained open after CloseRPC/process exit")
    if (
        not teardown
        or teardown[0]["rc"] != 0
        or any(stamp > teardown[0]["alive_until"] for stamp in closed_at)
    ):
        errors.append("ServoJ socket was not closed while caller was still alive")
    if peers != expected_connections:
        errors.append(f"expected {expected_connections} TCP connections, got {peers}")
    fault_case = mode not in ["normal", "close30", "idle_close"]
    for item in calls:
        should_fail = fault_case and item["index"] == 1
        expected_rc = (
            99
            if mode == "controller_error" and should_fail
            else -4
            if should_fail
            else 0
        )
        if item["rc"] != expected_rc:
            errors.append(
                f"unexpected return code at {item['index']}: "
                f"{item['rc']} (expected {expected_rc})"
            )
    if fault_case and calls and calls[1]["elapsed_ms"] > 250:
        errors.append(
            "fault exceeded 250ms test upper bound (configured deadline 60ms)"
        )
    result = {
        "case": mode,
        "exit_code": completed.returncode,
        "tcp_connections": peers,
        "tcp_closes": len(closed),
        "requests": requests,
        "calls": calls,
        "errors": errors,
        "passed": not errors,
        "library": [r["path"] for r in records if r["kind"] == "library"],
    }
    (output / (mode + ".json")).write_text(json.dumps(result, indent=2) + "\n")
    print(
        json.dumps(
            {
                "case": mode,
                "passed": not errors,
                "tcp_connections": peers,
                "errors": errors,
            }
        ),
        flush=True,
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--case", choices=CASES)
    parser.add_argument("--prepare-loopback", action="store_true")
    parser.add_argument(
        "--legacy", action="store_true", help="Compare normal single-point baseline"
    )
    args = parser.parse_args()
    if args.prepare_loopback:
        subprocess.run(["ip", "link", "set", "lo", "up"], check=True)
    args.output.mkdir(parents=True, exist_ok=True)
    cases = [args.case] if args.case else CASES
    if args.legacy and cases != ["normal"]:
        parser.error("--legacy requires --case normal")
    results = [
        run_case(args.probe.resolve(), args.output, case, args.legacy) for case in cases
    ]
    (args.output / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    raise SystemExit(0 if all(r["passed"] for r in results) else 1)
