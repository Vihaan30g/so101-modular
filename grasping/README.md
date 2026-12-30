# grasping/

Grasp pose generation for the autonomous pipeline (GraspGen-X).

**Status:** GraspGen-X proposes grasps, `so101_ik.py` fits them to the 5-joint arm, `so101_grasps.py` checks them, `viewer.py` shows them.
They run as stage 5 of the pipeline: [docs/ARCHITECTURE.md](../docs/ARCHITECTURE.md).

Plain Python (not a ROS package). These frameworks pin specific CUDA/PyTorch versions, so each one
runs in its own container (see [docker/](../docker/)). Upstream code is pulled in as a git submodule
or installed inside the image, not copied into this repo. The GPU server in
[pipeline/](../pipeline/) connects it to the rest of the system.
