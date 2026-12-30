# grasping/

Grasp pose generation for the autonomous pipeline (planned: GraspGen, GraspNet).

**Status:** GraspGen-X works with the SO101 gripper on saved frames. Commands: [CLAUDE.md](../CLAUDE.md).

Plain Python (not a ROS package). These frameworks pin specific CUDA/PyTorch versions, so each one
runs in its own container (see [docker/](../docker/)). Upstream code is pulled in as a git submodule
or installed inside the image, not copied into this repo. A thin ROS 2 node in `ros2_ws/` connects it
to the rest of the system.
