# so101_bridge: System Design

## 1. Goal

Let ROS 2 nodes (MoveIt, teleop, learning policies) command an SO-101 arm whose only driver is the LeRobot
Python API, without topics inside LeRobot and without mixing the two Python worlds
(ROS Humble: system Python 3.10; LeRobot: conda Python 3.12).

## 2. Architecture

```
 higher-level nodes ──► so101_bridge/bridge_node (C++, ROS 2) ──TCP loopback──► so101_server (Python, conda)
                         topics, services, status                                  │
                                                                                   ▼
                                                                    LeRobot SerialMotorsBus ─► STS3215 ×6
```

### 2.1 Server threads

```
 net thread (server.py)                             IO thread (controller.py)  ← the only bus user
 ──────────────────────                             ───────────────────────────────────────────────
 accept / recv / parse lines                        every 20 ms (50 Hz):
   P2/V2 → submit_*()  ──[small lock]──► cmd state    sync_read positions (+ currents)    1 transaction each
   M2/R2 → request queue ──────────────► requests     safety: limits, current, bus errors
 every 20 ms: send S2 state  ◄──[lock]── snapshot     sync_write Goal_Velocity / Goal_Position
 drain outbox (A2 acks, E2 events) ◄──── outbox       handle mode switch / fault reset between cycles
```

Rationale: a single owner of the serial bus needs no bus lock; the socket loop can never block on the bus;
six per-joint reads became one `sync_read`, which also makes current read-back cheap. The only shared data is
the latest command, the latest snapshot and two queues, all behind one short lock or thread-safe queues.

### 2.2 Control state

`mode ∈ {position, velocity}` × `fault ∈ {none, overcurrent_limited, overcurrent_torque_off, comm_error, internal}`.
A fault latches until `reset_fault`; while faulted, commands and mode changes are refused.

### 2.3 Mode switching

```
→ position : Goal_Velocity=0 · torque off · Operating_Mode=0 · Goal_Position := Present_Position
             · speed cap · full Torque_Limit · torque on
→ velocity : Goal_Velocity=0 · torque off · Operating_Mode=1 · Goal_Velocity=0 · full Torque_Limit · torque on
```
The goal is written before torque comes on, otherwise the servo would drive to whatever stale
`Goal_Position` its register holds.

## 3. Safety design

Single, central enforcement in the IO thread (not in the clients), for both modes.

* **Joint limits.** Hard = LeRobot calibration range, soft = configurable operating limit inside it.
  Position: beyond hard → reject, beyond soft → clamp. Velocity: re-evaluated every cycle against the
  *measured* position (`p + v·lookahead` vs soft limit); velocity is reduced so the joint lands on the soft
  limit, outward motion is blocked at/past it. Because velocity commands are persistent (no watchdog,
  deliberately), this per-cycle check is what stops a joint that nobody told to stop.
* **Current limits.** Per-joint threshold, debounced (`trip_time_s`). On trip: stop motion, lower the offending
  joint's `Torque_Limit` proportionally (`new = old · target/measured`), latch fault; if the current stays high
  for `escalate_after_s`, switch torque off. Reset restores torque.
* **Bus errors.** Zero velocity immediately, latch `COMM_ERROR` after N consecutive failures.
* **Fail closed.** No `Present_Current` register or an invalid calibration (e.g. 1-step gripper range) → refuse to start.
* **Not done on purpose:** a command-age watchdog (the higher level sends zero velocity when it is done).

## 4. Units and mappings

| quantity | mapping |
|---|---|
| arm joint angle | `rad = (raw − 2047)·2π/4096` for command **and** feedback (one mapping; the old feedback used a linear map onto the URDF limits, which disagreed with commands) |
| gripper | calibrated raw range ↔ URDF `[-0.1745, 1.745]` rad, linear, both directions |
| velocity | `raw steps/s = rad/s · 4096/2π` (≈ 651.9; `Goal_Velocity` unit is 1 step/s) |
| current | `Present_Current × 6.5 mA`; published as `effort` in amperes |
| direction | URDF and hardware positive directions are identical for all joints (drive_mode 0 asserted) |

`zero_reference: range_mid` switches the arm zero to the middle of the calibrated range if the homing pose
turns out not to match the URDF zero.

## 5. Protocol v2 (text lines, loopback only)

```
ROS → server   P2 <t> p0..p5 | V2 <t> v0..v5 | M2 <id> <position|velocity> | R2 <id>
server → ROS   S2 <t> mode fault clampmask p0..p5 i0..i5   (50 Hz)
               L2 <t> hardmin×6 hardmax×6 softmin×6 softmax×6 currentlimit×6   (on connect)
               A2 <id> ok|err <text>      E2 <t> info|warn|error <text>
```
Replaces v1 (`V1`/`P1`/`S1`, one port per mode). One port (50010), no authentication → binds `127.0.0.1` only.

## 6. Socket and process hygiene

`SO_REUSEADDR`; `flock` single-instance lock (kernel-released, survives `kill -9`); signals only set a flag and
all closing happens in `finally`; newest client replaces a stale one; ROS node closes in its destructor and
reconnects; launch sends SIGINT first with a long kill timeout so the server can release the serial port.

## 7. Problems from the first implementation and their status

| problem | status |
|---|---|
| velocity scale was a placeholder (150) | exact `4096/2π` |
| no velocity watchdog | kept on purpose; joint limits enforced every cycle |
| command/feedback used different mappings | one mapping for both (§4) |
| `0.0.0.0` bind, no authentication | `127.0.0.1`, non-loopback refused unless explicitly allowed |
| two packages / two servers / two ports | one package, one server, one port, mode by service |
| six serial reads per cycle on the socket thread | one `sync_read`; bus I/O in its own thread |
| no soft limits, no current protection | §3 |
| stale `Goal_Position` on switching to position | goal pinned to present before torque on |
| ports stuck after a crash | §6 |

## 8. Workspace scope

`ros2_ws/src/` holds only `so101_bridge` and `so101_description`. MoveIt, MTC, Pinocchio kinematics, the Cartesian-servo prototype and keyboard teleop live in `archive/` (not built); the bridge has no dependency on Pinocchio. A future controller only needs to publish `JointState` to `/so101/command/{position,velocity}`.

## 9. Known limits

* Hardware adapter not yet run on the physical arm (register names `Present_Current`, `Torque_Limit`,
  `Max_Torque_Limit` are assumed from LeRobot's STS3215 table; the server fails closed if absent).
* Current limits and soft-limit margins are starting values.
* No self-collision checking; software limits do not replace an emergency stop.
