# ServoJ TCP connection reuse

Version 0.0.11 selects SDK 2.3.8 XML-RPC (`comType=0`) for ServoMoveStart,
ServoJ and ServoMoveEnd. It ports the earlier SDK 2.3.2 persistent ServoJ
experiment without downgrading the SDK or replacing current driver protections.
The SDK source and matching headers are under `fairino_hardware/libfairino`.

Each `FRRobot` owns one ServoJ client for command port 20003. Successful replies
retain that connection for following commands, including the next motion goal.
CNDE state feedback remains separate. Start, end, stop and other SDK RPCs retain
their existing per-call connection behavior.

The client has no fixed command-count limit. A server `Connection: close` response
closes the socket after its reply; the next command opens a new connection. An
already-arrived idle FIN is detected before sending. The controller previously
advertised a 30-response limit for read-only queries. That observation is not a
measurement of actual ServoJ reuse, and it does not mean the controller resets.

The ServoJ deadline covers connect, send and response using a monotonic clock.
It defaults to 60 ms and is not extended by partial incoming data. Transport
failure, timeout, invalid HTTP framing or a non-integer XML-RPC result closes the
connection and returns `ERR_XMLRPC_CMD_FAILED`. The SDK never automatically
replays an uncertain command. With the default `servo_delay_guard_enabled=true`,
the driver latches that failure and does not acknowledge progress or release the
stream just because feedback remains fresh. Explicitly disabling the guard
retains legacy reset/restart and subsequent write behavior; it does not enable
automatic replay inside the SDK.
Initial connection loss can therefore still fail; reuse does not repair a lost
first handshake. Other SDK RPCs do not gain this deadline.

The CNDE snapshot and advancing controller-time protections from the UDP work
remain enabled, because SDK 2.3.8 uses that feedback path for TCP as well. The
observed constant CNDE wire counter is not used as the only freshness signal.
The existing 100 ms freshness, finite-state, stop, ownership and progress guards
remain. The experimental UDP branch is retained but not selected and continues
to reject replies whose command-specific meaning has not been established.

`RPC`, `CloseRPC` and destruction release the ServoJ client. Calls on a robot
instance must remain serialized; this change does not make the SDK thread-safe.
The new library is `libfairino_mf_tcp.so.2.3.8`, with a distinct SONAME from the
previous UDP library. All consumers must be rebuilt with the matching header.

Build from the workspace root, within the host's resource limits:

```bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
  --packages-select fairino_hardware \
  --cmake-args -DFAIRINO_SERVOJ_PERSISTENT_TCP=ON \
  -DFAIRINO_SERVOJ_TIMEOUT_MS=60 -DFAIRINO_SDK_TRANSPORT_TESTS=ON
```

`FAIRINO_SERVOJ_PERSISTENT_TCP=OFF` is the comparison build using per-call
ServoJ connections. `sdk_servoj_transport` runs real SDK calls against an
isolated loopback server, covering reuse, server close, missing/partial replies,
invalid responses and deadlines. `sdk_cnde_snapshot` checks feedback ownership
and freshness. Driver tests compile its real control path against SDK stubs and
check that Start/ServoJ/End select TCP and that transport failure cannot advance
acknowledgement or automatically replay a command.

Loopback tests do not establish physical tracking or controller acceptance.
Read-only queries to the real controller validate its HTTP connection policy,
not ServoJ execution. Live motion remains a separate verification step.
