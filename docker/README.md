# docker/

Container images for the parts of the pipeline that need their own environment
(e.g. GraspGen and other learned models with CUDA/PyTorch versions that clash with ROS or with each other).

**Status:** both images work. `grasping` holds GraspGen-X and SAM 2.1; `ros` holds ROS 2 Jazzy, Gazebo, MoveIt and MTC.
Start them with `./so101` in the repo root. How they work together: [docs/ARCHITECTURE.md](../docs/ARCHITECTURE.md).

## Layout

One folder per image, plus one compose file that starts them together:

```
docker/
├── compose.yaml          # starts the containers together (docker compose up)
├── ros/Dockerfile        # ROS 2 Jazzy, Gazebo, MoveIt 2, MTC, RViz
└── grasping/Dockerfile   # GraspGen-X + SAM 2.1 (GPU)
```

Rules that keep this manageable:

- **Code stays outside `docker/`.** A Dockerfile only describes the environment; the code it runs lives
  in `ros2_ws/`, `perception/`, `grasping/`. During development the code is *mounted* into the
  container, so edits on the host apply immediately without rebuilding the image.
- **Build from the repo root** so a Dockerfile can copy any folder:
  `docker build -f docker/grasping/Dockerfile -t so101/grasping .`
- **Containers talk over the network**, not through shared Python imports: here a small HTTP
  API between `ros` and `grasping`. ROS itself stays inside the `ros` container, away from the host's Humble.
- **Model weights and datasets are never committed.** Mount them from the host
  (e.g. `~/so101_data/`) and list them in `.dockerignore`.
- The hardware server (`so101_bridge`'s LeRobot side) keeps running on the host until there is a reason
  to containerise it: it needs the serial port and the `lerobot` conda env.
