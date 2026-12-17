# so101_bridge

One package that bridges ROS 2 and the SO-101 arm (LeRobot / Feetech STS3215).
It replaces `so101_position_control` + `so101_velocity_control` (now in [`archive/`](../../../archive/)).

```
 your node(s)                        so101_bridge (ROS 2, C++)                 so101_server (Python, LeRobot env)
 ────────────                        ─────────────────────────                 ──────────────────────────────────
 /so101/command/position  ─┐
 /so101/command/velocity  ─┼─►  bridge_node ──── TCP 127.0.0.1:50010 ────►  net thread ─► IO thread ─► Feetech bus
 srv /so101/set_mode      ─┤     (parse/forward)   (text lines, v2)          (parse)      (sync_read, safety,
 srv /so101/reset_fault   ─┘                                                              sync_write)
 /so101/actual_joint_states ◄─┐
 /so101/status              ◄─┴─  bridge_node ◄───────────────────────────  state / events / acks
```

Two processes because LeRobot needs its own Python (conda, 3.12) while ROS Humble uses
the system Python 3.10. They only talk through a localhost socket.

## Interfaces

| | type | meaning |
|---|---|---|
| `/so101/command/position` | `sensor_msgs/JointState` | `.position` [rad], all six joints named |
| `/so101/command/velocity` | `sensor_msgs/JointState` | `.velocity` [rad/s], all six joints named |
| `/so101/actual_joint_states` | `sensor_msgs/JointState` | `.position` [rad], `.effort` = motor current [A] |
| `/so101/status` | `so101_bridge/BridgeStatus` | connected, mode, fault, soft-limit mask, currents [mA] |
| `/so101/set_mode` | `so101_bridge/srv/SetMode` | `mode: position` or `mode: velocity` |
| `/so101/reset_fault` | `std_srvs/Trigger` | clear a latched over-current / bus fault |

Joint names: `shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper`.
A command for the wrong mode is ignored (and reported), never half-executed.

```bash
ros2 service call /so101/set_mode so101_bridge/srv/SetMode "{mode: velocity}"
ros2 topic echo /so101/status
```

## What the server guarantees

**Mode switching** (runs inside the IO thread, in this order):
- to *position*: write zero velocity → torque off → set mode → read present position and write it into
  `Goal_Position` → restore full torque limit → torque on. The arm never jumps to a stale goal.
- to *velocity*: write zero velocity → torque off → set mode → `Goal_Velocity = 0` → torque on.
- At start-up the goal is pinned to the present position before anything else.

**Joint limits** (central, both modes). Hard limit = LeRobot calibration range. Soft limit =
operating limit, inside the hard one (`soft_margin_deg`, or explicit `soft_min_deg/soft_max_deg`).

| command | rule |
|---|---|
| position target beyond **hard** | whole command rejected, event sent |
| position target beyond **soft** | that joint clamped onto the soft limit |
| velocity | every cycle (50 Hz) with the *measured* position: if `p + v·lookahead` would pass the soft limit, `v` is reduced so the joint lands on it. Outward motion is blocked at/past the limit, inward is allowed. So a velocity command left running still stops at the limit. |
| velocity | clamped to `max_velocity_rad_s` per joint and `max_raw_velocity` |

**Velocity is true servo velocity**: `raw = rad/s · 4096/2π` (≈ 651.9 steps/s per rad/s) goes straight to
`Goal_Velocity`. No integration into positions. There is **no command-age watchdog** (by design); only
a vanished ROS bridge (socket closed) stops velocity motion.

**Current limits** (per joint, `current_limit_ma`). If a joint stays above its limit for `trip_time_s`:
1. motion is stopped (velocity 0 / goal = present position),
2. that joint's `Torque_Limit` is lowered to the value expected to bring the current to
   `limited_torque_fraction` × limit (`new = old · target / measured`, floor `min_torque_fraction`),
3. fault `OVERCURRENT_LIMITED` is latched, commands are ignored,
4. if the current is *still* above the limit after `escalate_after_s`, torque is switched off
   (`OVERCURRENT_TORQUE_OFF`) — the arm goes limp.
`/so101/reset_fault` restores full torque and resumes (re-pinning the goal).
If the `Torque_Limit` register is unavailable the server goes straight to torque off. If `Present_Current`
cannot be read the server refuses to start (fail closed).

**Bus errors**: velocity is zeroed on the first failed cycle; after `comm_error_limit` consecutive
failures fault `COMM_ERROR` latches.

## Joint angle zero (please verify once)

Arm joints: `rad = (raw − 2047) · 2π/4096`, i.e. 0 = the pose LeRobot homes to ("middle" pose during
calibration). Command and feedback use this same mapping. The gripper maps its calibrated range linearly
onto the URDF range `[-0.1745, 1.745]` rad. Why 2047 and not the middle of the calibrated range: the range
middle moves every time you recalibrate (your three calibrations differ by ~100 raw steps ≈ 9°), which
would silently shift the URDF zero. If you find the arm's physical zero pose differs from the URDF zero
by more than a few degrees, set `control.zero_reference: range_mid` to get the old behaviour.

## Configuration

* `config/server.yaml` — everything about the hardware side (limits, currents, rates, port, robot id).
  Edit and restart the server; no rebuild. The server prints the effective limits at start-up.
* `config/bridge_node.yaml` — ROS parameters (topics, host, port).
* Environment overrides: `SO101_HOST`, `SO101_PORT`, `SO101_ROBOT_PORT`, `SO101_ROBOT_ID`, `SO101_CALIBRATION_DIR`.

Effective limits for `calib2.json` (the only one of your three with a usable gripper range):

| joint | hard [deg] | soft [deg] (8° margin) | current limit |
|---|---|---|---|
| shoulder_pan | −118.7 … 120.8 | −110.7 … 112.8 | 2000 mA |
| shoulder_lift | −114.3 … 106.6 | −106.3 … 98.6 | 2000 mA |
| elbow_flex | −105.5 … 92.1 | −97.5 … 84.1 | 2000 mA |
| wrist_flex | −113.3 … 98.3 | −105.3 … 90.3 | 2000 mA |
| wrist_roll | −179.9 … 180.0 | −169.9 … 170.0 (10°) | 2000 mA |
| gripper (URDF scale) | −10 … 100 | −5 … 95 (5°) | 2000 mA |

**The initial current limit is 2 A for every joint.** Read real values (`ros2 topic echo /so101/actual_joint_states --field effort`,
amps) at rest, under motion and while gripping, then optionally set each joint a comfortable margin above its normal peak.

## Sockets that can't get stuck

* Server binds with `SO_REUSEADDR` (restart works immediately), loopback only (`allow_non_loopback: false`
  refuses anything else).
* `flock` single-instance lock: a second server prints who holds it. The kernel releases it even after `kill -9`.
* `SIGINT/SIGTERM/SIGHUP` only set a flag; sockets, the IO thread and the serial port are closed in `finally`.
* A new ROS client replaces a stale one, so restarting the node always works. A dropped client stops velocity motion.
* The ROS node closes its socket in its destructor and reconnects every second.
* If something *is* holding the port: `ss -ltnp | grep 50010`, then stop that PID. No reboot needed.

## Run

```bash
# simulated arm, no hardware, no LeRobot (any machine):
ros2 launch so101_bridge bridge.launch.py start_server:=true simulate:=true

# real arm, server started by the launch file with the LeRobot python:
ros2 launch so101_bridge bridge.launch.py start_server:=true \
    server_python:=$HOME/miniforge3/envs/lerobot/bin/python

# or two terminals:  (1) LeRobot env:  python src/so101_bridge/scripts/so101_server.py
#                    (2) ROS shell:    ros2 launch so101_bridge bridge.launch.py
```

Server flags: `--config FILE`, `--simulate`, `--sim-calibration FILE`, `--log-level DEBUG`.

## Tests

```bash
python3 -m pytest src/so101_bridge/tests -q      # from ros2_ws/; no ROS, no LeRobot, no hardware needed
```
28 tests: unit conversion, limit rules, current monitor, mode-switch ordering (goal pinned before torque on,
zero velocity first), continuous soft-limit stop, over-current limiting/escalation/reset, bus failure, TCP
reconnect, stale-client replacement, port reuse after close, single-instance lock, loopback-only.

## Not verified on real hardware

This was developed without the arm. Verified: all of the above against a simulated servo bus, plus build and
end-to-end ROS run (services, topics, shutdown, port release). Not verified: the LeRobot adapter
(`server/so101_server/hardware.py`) against the real bus — in particular the register names `Present_Current`,
`Torque_Limit`, `Max_Torque_Limit` (it fails closed with a clear message if they are missing).
