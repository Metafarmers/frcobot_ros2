# Fairino hardware: acknowledged ServoJ progress

Version 0.0.11 uses TCP/XML-RPC for ServoJ, ServoMoveStart and ServoMoveEnd.
The pinned SDK 2.3.8 retains one ServoJ connection across commands and goals.
The server can close it; the next command then opens a new connection. There is
no client-side 30-command limit. Start, end and other RPCs keep their existing
per-call connections. See [TCP reuse](docs/tcp-reuse.md) for deadlines and tests.

Freshness uses advancing validated controller time, including when the CNDE wire
counter stays zero. The existing 100 ms freshness and stop/progress guards remain.
The previous UDP experiment is retained but is not selected by the driver.
Its unverified reply still returns `-10001`; see [UDP history](docs/udp-migration.md).
Work continues in the main workspace on `feature/fairino-servoj-tcp`; source,
staged build, installed binaries and running driver are separate states.

Version 0.0.7 adds optional `servo_progress` GPIO handles for the first-party
`mf_manipulator_controllers/ProgressController`. Deploy the controller, hardware,
`mf_manipulator_msgs`, FR5 description and controller settings together.

Successful delayed ServoJ replies acknowledge one command without discarding the
trajectory. The next send requires fresh advancing feedback and pacing. The
driver checks finite commands and feedback, safety state and command ownership.
Manual and automatic modes are admitted. Safety and SDK faults still stop.
Without these GPIO handles, legacy timing protection remains enabled.

`servo_progress_resource` selects the GPIO resource name. The consumer's
`mf_manipulator/docs/servo-delay-recovery.md` describes the common contract,
ownership and deadlines.

`test_write_hold` compiles the real hardware path against test SDK symbols. Its
`RealJtc*` cases use the installed JTC action server and exercise successful
delays, consecutive delays, endpoint ACK and fixed goals on the Servo controller.
The tests cannot connect to or enable hardware. They are not HIL evidence.
