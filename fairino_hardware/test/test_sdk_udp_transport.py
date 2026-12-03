"""Real SDK wire tests on isolated loopback; no robot endpoint is accepted."""

import argparse
import json
import os
import re
import select
import socket
import socketserver
import struct
import subprocess
import threading
from datetime import datetime, timedelta, timezone
from pathlib import Path

IP = "127.31.92.3"


class TCP(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True


class Instant(socketserver.BaseRequestHandler):
    def handle(self):
        try:
            while self.request.recv(4096):
                pass
        except OSError:
            pass


class CNDE(socketserver.BaseRequestHandler):
    def handle(self):
        # Synthetic configured state fields; not a physical dynamics simulator.
        self.server.connections += 1
        connection = self.server.connections
        buffer = b""
        count = 0
        started = False
        try:
            while True:
                readable, _, _ = select.select([self.request], [], [], 0.01)
                if readable:
                    chunk = self.request.recv(16384)
                    if not chunk:
                        return
                    buffer += chunk
                    while len(buffer) >= 6:
                        assert buffer[:2] == b"ZZ"
                        size = struct.unpack_from("<H", buffer, 4)[0] + 8
                        if len(buffer) < size:
                            break
                        frame, buffer = buffer[:size], buffer[size:]
                        assert frame[-2:] == b"\xa5\xa5"
                        if frame[3] == 1:
                            expected = b"robot_state,actual_joint_pos"
                            if self.server.mode != "state_no_clock":
                                expected += b",robot_time"
                            assert frame[8:-2] == expected
                        started = started or frame[3] == 2
                        self.request.sendall(
                            b"ZZ" + bytes([count % 256, 6]) + b"\x01\x00\x00\xa5\xa5"
                        )
                        count += 1
                if started:
                    mode = self.server.mode
                    tick = 0 if mode == "state_frozen" else count
                    if mode == "state_reconnect_forward":
                        tick += (connection - 1) * 10000
                    stamp = datetime(2026, 12, 3, 18, tzinfo=timezone.utc) + timedelta(
                        milliseconds=tick * 8
                    )
                    clock = [
                        stamp.year,
                        stamp.month,
                        stamp.day,
                        stamp.hour,
                        stamp.minute,
                        stamp.second,
                        stamp.microsecond // 1000,
                    ]
                    if mode == "state_backward" and count == 20:
                        clock[-1] = 0
                    if mode == "state_invalid_time":
                        clock[1] = 257
                    if mode == "state_invalid_date":
                        clock[1:3] = [2, 30]
                    if mode == "state_bad_leap":
                        clock[:3] = [2100, 2, 29]
                    if mode == "state_valid_leap":
                        clock[:3] = [2000, 2, 29]
                    payload = struct.pack("<B6d7i", 1, 1.25, 0, 0, 0, 0, 0, *clock)
                    if mode == "state_no_clock":
                        payload = payload[:-28]
                    if mode == "state_short":
                        payload = payload[:-1]
                    if mode == "state_oversized":
                        payload = bytes(5000)
                    if (
                        mode.startswith("state_reconnect_")
                        and connection == 1
                        and count == 25
                    ):
                        return
                    self.request.sendall(
                        b"ZZ"
                        + bytes(
                            [
                                0
                                if mode.startswith("state_constant_count")
                                else count % 256,
                                4,
                            ]
                        )
                        + struct.pack("<H", len(payload))
                        + payload
                        + b"\xa5\xa5"
                    )
                    count += 1
        except OSError:
            pass


class Datagram(socketserver.BaseRequestHandler):
    def handle(self):
        data, sock = self.request
        parts = data.decode().split("III")
        assert len(parts) == 6 and parts[0] == "/f/b" and parts[-1] == "/b/f"
        counter, command, length = map(int, parts[1:4])
        content = parts[4]
        assert len(content) == length
        assert command in (376, 689, 690)
        match = re.match(r"ServoJ\(\{([^}]+)\}", content)
        index = round(float(match.group(1).split(",")[0]) * 1000) if match else -1
        self.server.requests.append(
            {
                "counter": counter,
                "command": command,
                "index": index,
                "content": content,
                "peer": list(self.client_address),
            }
        )

        def respond(value="0", count=counter, cmd=command, sender=sock):
            wire = f"/f/bIII{count}III{cmd}III{len(value)}III{value}III/b/f".encode()
            try:
                sender.sendto(wire, self.client_address)
            except OSError:
                pass

        mode = self.server.mode
        fault = command == 376 and index == 1
        if mode == "start_drop" and command == 689:
            return
        if mode == "reply_one":
            respond("1")
            return
        if mode == "end_error" and command == 690:
            respond("99")
            return
        if fault and mode == "drop":
            return
        if fault and mode == "error":
            respond("99")
            return
        if fault and mode == "malformed":
            respond("not-an-integer")
            return
        if fault and mode == "malformed_frame":
            sock.sendto(
                f"/f/bIII{counter}III{command}III2III1III/b/f".encode(),
                self.client_address,
            )
            return
        if fault and mode == "wrong_count":
            respond(count=(counter + 1) % 256)
            return
        if fault and mode == "wrong_command":
            respond(cmd=690)
            return
        if fault and mode == "foreign_peer":
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
                other.bind((IP, 0))
                respond(sender=other)
            return
        if fault and mode == "late":
            # Arrive while the next request is pending, not the original request.
            threading.Timer(0.1, respond).start()
            return
        if mode == "late" and index == 2:
            threading.Timer(0.05, respond).start()
            return
        if fault and mode == "delay":
            threading.Timer(0.025, respond).start()
            return
        respond()
        if mode == "duplicate":
            respond()


def run_case(probe, output, mode):
    servers = []
    udp = None
    try:
        for port, cls, handler in [
            (20005, TCP, CNDE),
            (8080, TCP, Instant),
            (20007, socketserver.UDPServer, Datagram),
        ]:
            server = cls((IP, port), handler)
            server.mode = mode
            server.requests = []
            server.connections = 0
            servers.append(server)
            if port == 20007:
                udp = server
            threading.Thread(target=server.serve_forever, daemon=True).start()
        result = subprocess.run(
            [str(probe), mode],
            text=True,
            capture_output=True,
            timeout=20,
            check=False,
            # Prefer this probe's SDK to the workspace's currently installed SDK.
            env={**os.environ, "LD_LIBRARY_PATH": str(probe.resolve().parent)},
        )
    finally:
        for server in servers:
            server.shutdown()
            server.server_close()
    (output / f"{mode}.log").write_text(result.stdout + result.stderr)
    calls = [
        json.loads(line[6:])
        for line in result.stdout.splitlines()
        if line.startswith("PROBE ")
    ]
    servos = [call for call in calls if call["method"] == "servo"]
    states = [
        json.loads(line[6:])
        for line in result.stdout.splitlines()
        if line.startswith("STATE ")
    ]
    if mode == "state_oversized":
        assert result.returncode == 3 and not udp.requests, (
            result.returncode,
            result.stdout,
            result.stderr,
        )
        return {"mode": mode, "passed": True, "rpc_rejected": True}
    if mode.startswith("state_"):
        assert result.returncode == 0, (result.returncode, result.stdout, result.stderr)
        assert len(states) == 21 and not udp.requests, (states, udp.requests)
        if mode.startswith("state_constant_count") or mode in (
            "state_valid_leap",
            "state_reconnect_forward",
        ):
            assert all(s["rc"] == 0 and s["joint"] == 1.25 for s in states), states
            assert len({s["frame"] for s in states}) > 1, "Live source clock ignored"
        else:
            assert all(s["rc"] != 0 for s in states), "Invalid/frozen source accepted"
        return {"mode": mode, "passed": True, "states": states}
    expected_count = 300 if mode == "normal" else 3
    assert result.returncode == 0, (result.returncode, result.stdout, result.stderr)
    assert len(servos) == expected_count, calls
    assert len(udp.requests) == expected_count + 2, udp.requests
    assert len({tuple(r["peer"]) for r in udp.requests}) == 1
    assert [r["index"] for r in udp.requests if r["command"] == 376] == list(
        range(expected_count)
    ), "Lost or repeated ServoJ on the wire"
    # A correlated packet is reception evidence, not a verified servo result.
    # No documented mapping exists for these three methods, including raw 0/1.
    unverified = -10001
    missing = mode in (
        "drop",
        "wrong_count",
        "wrong_command",
        "foreign_peer",
        "late",
        "malformed_frame",
    )
    assert [c["rc"] for c in servos] == [
        -16 if missing and i == 1 else unverified for i in range(expected_count)
    ], calls
    assert calls[0]["rc"] == (-16 if mode == "start_drop" else unverified), calls
    assert calls[-1]["rc"] == unverified, calls
    replies = [
        json.loads(line[6:])
        for line in result.stdout.splitlines()
        if line.startswith("REPLY ")
    ]
    assert replies, "Raw response callback was lost"
    if mode == "reply_one":
        assert all(r["body_hex"] == "31" for r in replies), replies
    assert max(c["ms"] for c in calls) < 250, calls
    if mode == "delay":
        assert servos[1]["ms"] >= 20, "Returned before controller response"
    if mode == "late":
        assert servos[2]["ms"] >= 40, "Late reply acknowledged another command"
    states = [
        json.loads(line[6:])
        for line in result.stdout.splitlines()
        if line.startswith("STATE ")
    ]
    assert len(states) == 2 and all(s["rc"] == 0 and s["joint"] == 1.25 for s in states)
    assert states[0]["frame"] != states[1]["frame"], (
        "Feedback frame counter did not advance"
    )
    return {
        "mode": mode,
        "passed": True,
        "calls": calls,
        "requests": udp.requests,
        "states": states,
        "replies": replies,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--probe", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--case")
    args = parser.parse_args()
    # This tool is invoked through unshare -Urn, with no external network route.
    subprocess.run(["ip", "link", "set", "lo", "up"], check=True)
    args.output.mkdir(parents=True, exist_ok=True)
    cases = (
        [args.case]
        if args.case
        else [
            "normal",
            "reply_one",
            "drop",
            "error",
            "malformed",
            "malformed_frame",
            "wrong_count",
            "wrong_command",
            "foreign_peer",
            "late",
            "delay",
            "duplicate",
            "start_drop",
            "end_error",
            "state_constant_count",
            "state_constant_count_no_reconnect",
            "state_frozen",
            "state_backward",
            "state_invalid_time",
            "state_invalid_date",
            "state_short",
            "state_oversized",
            "state_bad_leap",
            "state_valid_leap",
            "state_no_clock",
            "state_reconnect_backward",
            "state_reconnect_forward",
        ]
    )
    results = []
    for mode in cases:
        try:
            record = run_case(args.probe, args.output, mode)
        except (AssertionError, subprocess.TimeoutExpired) as error:
            record = {"mode": mode, "passed": False, "error": str(error)}
        results.append(record)
        print(
            json.dumps({k: v for k, v in record.items() if k != "requests"}), flush=True
        )
    (args.output / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    return 0 if all(record["passed"] for record in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
