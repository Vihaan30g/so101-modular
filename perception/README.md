# perception/

Object detection and segmentation for the autonomous pipeline (planned: Grounding DINO / DINOv2, SAM).

**Status:** SAM 2.1 segmentation and object clouds work, as stages 3 and 4 of the pipeline: [docs/ARCHITECTURE.md](../docs/ARCHITECTURE.md).

Plain Python (not a ROS package), so it can run in its own container with its own CUDA/PyTorch
versions (see [docker/](../docker/)). The GPU server in [pipeline/](../pipeline/) connects it to
the rest of the system.
