# SO-101 Autonomous Manipulation

### WORK IN PROGRESS

An autonomous pick-and-place pipeline for the low-cost SO-101 arm: perception (detection and segmentation),
learned grasp generation, motion planning with MoveIt 2 and custom IK, and a safe ROS 2 ⇄ LeRobot hardware
bridge. The same stack will be the base for a camera-based master arm and for imitation and reinforcement learning.

## Repository layout

```
so101-modular/
├── ros2_ws/                # colcon workspace (ROS 2 Humble)
│   └── src/
│       ├── so101_bridge/       ROS 2 ⇄ LeRobot hardware bridge
│       └── so101_description/  URDF, meshes, RViz
├── perception/             # detection / segmentation (SAM, DINO), plain Python    [planned]
├── grasping/               # grasp generation (GraspGen, GraspNet), plain Python  [planned]
├── docker/                 # container images for the components that need them   [planned]
├── docs/                   # design notes and test plans
├── tools/                  # developer scripts (clean ROS shell, ...)
└── archive/                # earlier packages, kept for reference, never built
```

- **ROS 2 code** lives only in `ros2_ws/`. Robot-side packages (MoveIt config, IK, task logic, thin ROS
  wrappers for perception and grasping) are added to `ros2_ws/src/`.
- **Non-ROS code** (learned models with their own CUDA/PyTorch stacks) lives in top-level folders and
  runs in its own container. It talks to ROS over topics/services or a small network API, never by
  importing ROS packages directly. See [docker/](docker/).

## Status

| component | status |
|---|---|
| [`so101_bridge`](ros2_ws/src/so101_bridge/README.md) | position + velocity control (switch by service), joint/current safety, localhost TCP. Simulated and unit-tested; real-arm test pending ([test plan](docs/bridge_hardware_test.md)). |
| [`so101_description`](ros2_ws/src/so101_description/README.md) | done |
| MoveIt 2, custom IK | to be rebuilt from [archive/](archive/) |
| perception, grasping, docker | planned |

Bridge design and rationale: [docs/bridge_design.md](docs/bridge_design.md).

## Clean environment

`tools/ros_shell.sh` opens a clean sub-shell (`env -i bash --norc`: no `.bashrc`, no conda, no
`/opt/openrobots`) with ROS 2 and `ros2_ws/install` sourced, starting in `ros2_ws/`. Nothing global is
modified; closing it discards everything.

```bash
tools/ros_shell.sh                                            # interactive
tools/ros_shell.sh -- colcon build --packages-select so101_bridge so101_description
```
It keeps your DDS choice (`RMW_IMPLEMENTATION` if set, Cyclone if installed, else FastDDS).

## Workstation setup (the machine with the arm)

1. **Get the code**: `git pull` in the repo. After pulling this layout once, delete the stale
   `build/ install/ log/` at the repo root (the workspace now builds in `ros2_ws/`).
2. **LeRobot environment** (you already have one called `lerobot` on the workstation; check it):
   ```bash
   conda activate lerobot
   python -c "import lerobot, yaml; print('ok')"        # if yaml is missing: pip install pyyaml
   ```
   Do **not** `source` ROS in this terminal. The server must use the conda Python.
3. **Serial permission** (once): `sudo usermod -aG dialout $USER`, then log out/in. Find the port with
   `lerobot-find-port`. Set it in `ros2_ws/src/so101_bridge/config/server.yaml` (`robot.serial_port`) if it is not `/dev/ttyACM0`.
4. **Calibration file**: the server reads LeRobot's calibration for `robot.id` (default `calib2`,
   `~/.cache/huggingface/lerobot/calibration/robots/so_follower/calib2.json`). **Check the gripper range**:
   `calib1.json` has 2040…2047 and `calib3.json` has 2046…2047 for the gripper (7 and 1 step wide: the gripper
   was not moved during that calibration). The server refuses to start on such a file. `calib2.json` (2044…3529) is fine.
5. **Build** the bridge (plain world):
   ```bash
   tools/ros_shell.sh -- colcon build --packages-select so101_bridge so101_description
   ```
6. **Test without the arm first**:
   ```bash
   python3 -m pytest ros2_ws/src/so101_bridge/tests -q
   tools/ros_shell.sh -- ros2 launch so101_bridge bridge.launch.py start_server:=true simulate:=true
   ```
   then, in a second `tools/ros_shell.sh`: `ros2 topic echo /so101/status`, `ros2 service call /so101/set_mode ...`.
7. **Real arm, first run**: support the arm (torque goes off when the server exits).
   ```bash
   tools/ros_shell.sh -- ros2 launch so101_bridge bridge.launch.py start_server:=true \
        server_python:=$HOME/miniforge3/envs/lerobot/bin/python
   ```
   Read the printed limit table. Then check, in this order:
   - joint zero: command all zeros in position mode and compare the physical pose with the URDF zero
     (see "Joint angle zero" in the package README),
   - small position moves, then `set_mode velocity` and small velocities (e.g. 0.1 rad/s),
   - currents at rest / moving / gripping (`ros2 topic echo /so101/actual_joint_states --field effort`) and
     set `current_limit_ma` per joint,
   - one limit test at low speed toward a soft limit (the joint must stop on it).
8. **Teleop**: any node that publishes `JointState.velocity` to `/so101/command/velocity` (after `set_mode velocity`).

## Safety notes

The software limits do not replace a hardware emergency stop. Test at low speed with the arm clear of people
and obstacles. With `torque_off_on_exit: true` the arm goes limp when the server stops: support it.
