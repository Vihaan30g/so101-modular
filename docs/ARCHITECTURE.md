# Architecture of the autonomous pick-and-place pipeline

The robot looks at a table, chooses an object, works out how to grasp it, plans the whole motion, carries it out, and looks
again to check the result. No person picks the object or the grasp. Everything currently runs in simulation (Gazebo).

## 1. The idea in one picture

```mermaid
flowchart LR
  subgraph ros["Container: ros (ROS 2 Jazzy, mostly CPU)"]
    GZ["Gazebo<br/>arm, table, camera, objects"]
    RUN["runner<br/>decides what happens next"]
    MTC["pick_place_server<br/>MoveIt Task Constructor"]
    MG["move_group + controllers"]
    RVIZ["RViz"]
  end
  subgraph gpu["Container: grasping (GPU)"]
    SRV["server: SAM 2.1 + GraspGen-X<br/>loaded once, stays in GPU memory"]
  end
  DISK[("outputs/runs/&lt;id&gt;/<br/>one folder per stage")]
  GZ -- "colour, depth, camera pose" --> RUN
  RUN -- "do stage N of this run (HTTP)" --> SRV
  RUN -- "grasps, shapes, places (ROS action)" --> MTC
  MTC -- plan --> MG -- "joint commands" --> GZ
  MTC -. "every stage" .-> RVIZ
  RUN <--> DISK
  SRV <--> DISK
```

Three rules shape everything else:

1. **A run is a folder.** Each stage reads the folders of earlier stages and writes its own. Nothing important exists only in
   memory, so every step can be opened, checked and repeated alone.
2. **Models are loaded once.** One GPU process holds both networks and answers requests. Loading takes about 7 s, using them well
   under 1 s.
3. **The pipeline does not know it is in a simulation.** It uses camera topics, TF and a trajectory controller. The real camera and
   arm replace Gazebo behind the same interfaces.

## 2. The stages

| # | Stage | What it does | Runs in | Main files | If it goes wrong, look at |
|---|---|---|---|---|---|
| 1 | `capture` | One colour and one depth image with the same time stamp, intrinsics, camera pose | ros | `rgb.png`, `depth.npy`, `meta_data.json` | `depth.png`: holes, wrong range |
| 2 | `detect` | Points above the table, grouped into objects; a box around each | GPU server (CPU work) | `objects.json` | `boxes.png`: missing, merged or false objects |
| 3 | `segment` | Box → exact outline (SAM 2.1 tiny) | GPU | `mask.png` | `mask_overlay.png`: spills over the edge |
| 4 | `cloud` | Mask + depth → clean object cloud, surroundings, solid stand-in shape | GPU server (CPU work) | `clouds.npz`, `target_hull.json` | size in mm, table height error |
| 5 | `grasps` | Propose, fit to the arm, score, check, rank | GPU + CPU | `grasps.npz` | `outcomes` in the report; `./so101 view` |
| 6 | `plan` | Whole motion with MoveIt Task Constructor | ros | `mtc.json` | `mtc.txt`: solutions and failures per MTC stage |
| 7 | `execute` | Sends the plan to the controllers | ros | `result.json` | the Gazebo window, `./so101 logs ros` |
| 8 | `verify` | Looks again: gone from the old spot, standing in the new one? | both | `boxes.png` | before/after pictures in the report |

`run.json` holds the result, time and peak GPU memory of every stage. `report.html` shows all of it on one page.

**What happens inside `grasps`.** This is where most of the difficulty is, because the arm has 5 joints and the gripper has only
one moving jaw:

1. GraspGen-X proposes 450 grasps. Each is also tried turned by 180°, since the fixed jaw then sits on the other side.
2. Each grasp is turned by the smallest angle that lets a 5-joint arm reach it. The point between the fingertips stays where it is
   (`grasping/so101_ik.py`, an exact solution, about 3 µs per pose).
3. The turned grasps are scored again by GraspGen-X's own scoring network, so a bad turn gets a bad score.
4. The hand is shifted so that the fixed jaw starts beside the object, and only the moving jaw has to travel.
5. Rejected, with the reason recorded: out of reach, no straight approach, too wide, far side not seen by the camera, touches the
   table, the surroundings or the object.

**What happens inside `plan`.** One MTC task holds all the grasps at once:

```
current state → open → move to pick → [approach · grasp · close on object · attach · lift]
              → move to place → [lower · place · open · detach · retreat] → go home
```

MTC tries the best grasp first. If any later step is impossible with it, for example there is no way to put the object down, MTC falls
back to the next grasp by itself. Three stages are our own (`ros2_ws/src/so101_tasks`): the list of grasps, closing until the jaws touch the
object, and place poses that a 5-joint arm can reach.

## 3. Who talks to whom

| From → to | How | Why this way |
|---|---|---|
| runner → GPU server | HTTP on Docker's private network, a few hundred bytes | Python's standard library is enough; easy to try with `curl` |
| images, clouds, grasps | files in the shared `outputs/` folder | no copying through a network, and it *is* the debug record |
| runner → `pick_place_server` | ROS action `so101_interfaces/PickPlace` | long job with progress, cancel and result |
| `move_group` → controllers | `FollowJointTrajectory` | the standard interface; the real arm will use it too |
| table size, camera pose, home pose | `so101_moveit_config/config/cell.yaml` | one place; Gazebo, MoveIt and TF all read it |

All ROS nodes live in one container and only talk inside it, so they never mix with ROS 2 Humble on the host. If the two containers ever
run on different machines, they need a shared folder, or the server must accept the files in the request.

**Frames.** `base_link` is the robot: x forward, y left, z up. Clouds and grasps are stored in the camera's optical frame: x right, y down,
z forward. `T_base_cam` in `1_capture/meta_data.json` connects them. A name like `T_base_cam` means "takes camera coordinates to base
coordinates". Units are metres.

## 4. GPU, RAM and time

The card has 8 GB, shared with the desktop. The design keeps it small:

- **One process for both networks**, not one each: a single CUDA context and a single copy of PyTorch.
- **SAM 2.1 tiny**: as good as the large model on our tests, at a fraction of the memory.
- **One GPU job at a time**, by a lock. Peak memory is the larger of the two jobs, not their sum.
- **A 60 % memory cap** on the server. If something needs too much, the server reports an error instead of crashing Gazebo or the desktop.
- **The simulated camera renders only while someone listens** (lazy bridge). Between captures it costs nothing.
- **No deep learning in the ROS container.** The GPU only draws there.
- **The scene is thinned to one point per 3 mm** before the CPU checks.

Measured on this machine (RTX A4000, Ryzen 9 5950X):

| | GPU memory | RAM |
|---|---|---|
| GPU server, both models loaded, including working space | 1.7 GB | 2.3 GB |
| Simulation with the Gazebo and RViz windows | 0.85 GB | 1.5 GB |
| Simulation without windows | 0.25 GB | 0.8 GB |

| Stage | Typical time |
|---|---|
| capture | 0.4 s |
| detect, segment, cloud | 0.15 s, 0.15 s, 0.3 s |
| grasps | 1 to 3 s, of which the networks need about 0.3 s |
| plan | about 0.8 s, up to 4.5 s |
| execute | 13 to 15 s at normal speed; the arm's motion decides the total |
| verify | 0.3 to 1 s |

## 5. Working with it

```bash
./so101 build            # first time, and after changing C++
./so101 up               # GPU server + simulation, with the Gazebo and RViz windows
./so101 run --until plan # everything except moving
./so101 run              # pick one object
./so101 run --all        # clear the table
./so101 report           # what happened in the latest run
```

**Finding a problem.** Open the report, find the first stage that looks wrong, fix its cause, and repeat only from there:

```bash
./so101 step grasps      # repeat one stage of the latest run with the current code and config.yaml
./so101 view             # look at every grasp, and why the rejected ones were rejected
```

In RViz, the *Motion Planning Tasks* panel lists every MTC stage. Click a solution to replay it. Red numbers are failed attempts.

**Settings.** `pipeline/config.yaml` for behaviour (workspace, places, limits), `cell.yaml` for geometry, `so101_sim/config/scenes.yaml` for the
simulated objects. `config.yaml` needs no restart. `cell.yaml` and `scenes.yaml` need `./so101 up`.

**Measuring.** `./so101 trials 4` shuffles the objects, clears the table, and scores the result with the simulator's true positions, which
the pipeline itself never sees. Use it after every change; one good run proves little.

## 6. Where the code is

```
so101                      the one command
pipeline/                  runner.py (order of stages), stages.py (stages 2-5), server.py (GPU), ros_io.py (camera, action),
                           report.py, trials.py, config.yaml
perception/                segment.py (SAM), object_cloud.py (cleaning)
grasping/                  so101_grasps.py (GraspGen-X and checks), so101_ik.py (reach), viewer.py, so101_gripper/
ros2_ws/src/
  so101_description/       CAD meshes and URDF
  so101_moveit_config/     cell.yaml, light collision shapes, MoveIt and controller settings
  so101_sim/               Gazebo world, bridge, launch file
  so101_interfaces/        PickPlace action
  so101_tasks/             the MTC task (C++)
  so101_bridge/            existing real-arm bridge (Humble), not part of this yet
docker/                    one Dockerfile per container, compose.yaml
```

## 7. From simulation to the real robot

| Part | Now | Later | What changes |
|---|---|---|---|
| Camera | Gazebo RGB-D, perfect depth | ZED 2i node with the same three topics | `cell.yaml`: measured pose; topic names |
| Camera pose | exact, from `cell.yaml` | hand-eye calibration, error in mm | the stage 4 table check already shows a wrong pose |
| Arm | `gz_ros2_control` | the SO101 bridge as a `ros2_control` driver | `hardware` option in `so101_moveit_config` |
| Grip | friction in the simulator | current limit on the gripper servo | squeeze and speed need tuning |

Nothing here can move the real arm: the robot description only accepts `gazebo` or `mock`. Before real use, `allowed_start_tolerance` in
`moveit_controllers.yaml` must be reviewed (it is off, because the jaws stop on the object), and the rules in `PROJECT_SPEC.md`, section 4, apply.

## 8. Known limits

- Not reliable yet: 27 of 36 objects placed in random scenes. Causes and next steps are in [PROGRESS.md](PROGRESS.md).

- One camera sees one side. The back of an object is assumed to be flat where the visible part ends.
- `detect` separates objects by gaps. Things that touch become one object. A detector with names ("the red cup") can replace this stage
  without touching the others, as long as it writes `objects.json`.
- Objects must be 8–55 mm wide where they are gripped.
- A lost object is noticed only at stage 8, not while carrying.
