# perception/

Object detection and segmentation for the autonomous pipeline (planned: Grounding DINO / DINOv2, SAM).

**Status: not started.**

Plain Python (not a ROS package), so it can run in its own container with its own CUDA/PyTorch
versions (see [docker/](../docker/)). A thin ROS 2 node in `ros2_ws/` connects it to the rest of
the system.
