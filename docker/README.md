# docker/

Container images for the parts of the pipeline that need their own environment
(e.g. GraspGen and other learned models with CUDA/PyTorch versions that clash with ROS or with each other).

**Status:** `grasping` is built and also holds SAM 2.1 in its own Python environment; `ros2` is still to come. Commands: [CLAUDE.md](../CLAUDE.md).

## Planned layout

One folder per image, plus one compose file that starts them together:

```
docker/
├── compose.yaml          # starts the containers together (docker compose up)
├── ros2/Dockerfile       # ROS 2 Jazzy + MoveIt 2 + this repo's ros2_ws
└── grasping/Dockerfile   # GraspGen / GraspNet (GPU)
```

Rules that keep this manageable:

- **Code stays outside `docker/`.** A Dockerfile only describes the environment; the code it runs lives
  in `ros2_ws/`, `perception/`, `grasping/`. During development the code is *mounted* into the
  container, so edits on the host apply immediately without rebuilding the image.
- **Build from the repo root** so a Dockerfile can copy any folder:
  `docker build -f docker/grasping/Dockerfile -t so101/grasping .`
- **Containers talk over the network**, not through shared Python imports: either ROS 2 topics/services
  (`network_mode: host`, same `ROS_DOMAIN_ID`), or a small request/response API (e.g. ZeroMQ, gRPC)
  for containers without ROS.
- **Model weights and datasets are never committed.** Mount them from the host
  (e.g. `~/so101_data/`) and list them in `.dockerignore`.
- The hardware server (`so101_bridge`'s LeRobot side) keeps running on the host until there is a reason
  to containerise it: it needs the serial port and the `lerobot` conda env.
