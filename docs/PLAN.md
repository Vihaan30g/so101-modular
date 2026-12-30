# Plan: classical grasping pipeline (written 2026-12-30, approved 2026-12-30)

> The original plan. What was actually built is in [ARCHITECTURE.md](ARCHITECTURE.md).

## Architecture
```
RGB + depth + K -> [perception] SAM mask -> object cloud + scene cloud
                -> [grasping]   GraspGenX -> ranked grasps, camera frame
                -> [ros2]       camera-to-base -> IK + collision filter -> MTC
```

Two images (user decision 2026-12-30; SAM shares the first one in its own environment):

| Image | Contents | Why separate |
|---|---|---|
| `grasping` | Python 3.12, PyTorch CUDA 13.0, GraspGenX, Viser; SAM 2.1 in `/opt/venv-sam` | pins numpy 1.26.4; the slowest to build |
| `ros2` | ROS 2, MoveIt, MTC, RViz, bridge | needs no PyTorch, so it stays small for deployment |

Perception and grasping exchange files first (`.npz` with documented fields), then use a small
network service from phase 5. Viewers: Viser on `127.0.0.1:8080`; RViz through the X11 socket, as the
host user, without privileged mode.

## Version choices
| Item | Choice | Reason |
|---|---|---|
| GraspGenX | upstream commit `16349a5c5d5cea1da6c3b0541d60c8312f0b0db6` | its `graspgenx/` package matches the local copy that already ran |
| PyTorch | 2.14.1 + CUDA 13.0 | the version that ran here; driver 580 supports it |
| Inference | standard PyTorch, not the TensorRT runtime | about 1 s per object is enough; much simpler build |
| Weights | mount the existing 3.2 GB checkpoint folder read-only | no download |
| Segmentation | SAM 2.1 tiny vs small, point or box prompt | measure on our data in phase 3 |
| ROS (approved) | Jazzy, Ubuntu 24.04 container | newer MTC (0.1.8 vs 0.1.3) and TRAC-IK available as packages; Humble support ends May 2027 |

The repo's bridge is Humble today. Moving to Jazzy means rebuilding and retesting it in the
container. The host's Humble stays untouched. Humble and Jazzy nodes should not be mixed.

## Phases, evidence and manual steps
| Phase | Work | Evidence | Manual steps |
|---|---|---|---|
| 1 | Build `grasping`, compose file, upstream demo | demo grasps in the browser, from the container | open a local URL |
| 2 | Rebuild the SO101 gripper config from this repo's URDF | overlay of axes, jaws and sweep volumes | gripper wizard, guided |
| 3 | SAM, mask shrink, outlier filter, SO101 grasps, viewer | cloud with scored grasps, before/after clouds, screenshots | inspect in the browser |
| 4 | ZED 2i and camera-to-base calibration | grasps in the base frame, error in mm | connect camera, print and move target |
| 5 | MoveIt config, IK comparison, filtering, MTC | survivors out of N, full task in RViz | none expected |
| 6 | Real arm, one motion at a time | each motion approved | power switch, approval per run |

## Known risks
1. **5 joints.** Report IK survivors against orientation tolerance; compare KDL, TRAC-IK, pick_ik and a
   closed-form solver. The archived MoveIt config uses KDL.
2. **Gripper config.** The existing one is a starting point only (see findings in `PROGRESS.md`).
3. **Opening.** About 68 mm at the chosen open pose. Start with light objects 15-55 mm wide. Measure the real
   gripper before relying on this.
4. **Clean test depth.** The simulated depth has no stereo noise, so success on it says nothing about ZED
   depth quality.
5. **GPU memory is 8 GB, not 16 GB.** Run models one after another.
