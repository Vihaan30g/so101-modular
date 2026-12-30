# SO101 grasping: working rules

Status, read first: `docs/PROGRESS.md`. Design: `docs/ARCHITECTURE.md`. History: `docs/PROJECT_LOG.md`. Brief: `PROJECT_SPEC.md`.

## Conventions
- **Git: never `git add`, `commit` or `push`. The user does all git steps.** (Overrides the spec.)
- Everything new runs in Docker. Install nothing on the host and do not change drivers or global config.
- Read-only: `/opt/isaac-sim/projects/**`, `~/GraspGenX`, `~/graspgen_module*`, `~/META_SAM_builddump`.
- Do not remove or prune existing images, containers or volumes.
- Layout: `docker/` environments, `grasping/` and `perception/` plain Python, `pipeline/` stages and runner, `ros2_ws/src/` ROS 2.
- `data/`, `outputs/` and weights stay out of git. No hard-coded host paths; use a compose `.env`.
- Units are metres. Name transforms `T_target_source`. State the camera convention (optical or OpenGL).
- Teach briefly while working: what, why, and how to do it by hand.
- Stop after each phase and wait for approval. Update `docs/PROGRESS.md` after each step.
- Report something as working only if it was run; otherwise label it untested.

## Safety
- Never move the real arm, enable torque or write servo settings without an explicit yes for that run.
- First hardware runs: low speed and torque, joint limits, table and camera in the collision scene, user at the power switch.
- Give `sudo` commands to the user. Use mock or simulated controllers for development.

## Commands
```bash
cp docker/.env.example docker/.env      # first time only, then edit the paths
./so101 build                           # images + ROS workspace; again after changing C++ or adding files to a ROS package
./so101 up [mixed|single]               # GPU server + simulation with windows. HEADLESS=1 without, SPEED=3 faster
./so101 run [--all] [--until plan]      # results in outputs/runs/<id>/, summary in report.html
./so101 step grasps | view | report | home | trials 4 | logs | shell | down        # ./so101 alone explains them
# saved frame, no simulation needed: ./so101 run --frame /workspace/data/samples/scene_00 --box u0,v0,u1,v1
# reach self-test: docker compose -f docker/compose.yaml exec grasping python /workspace/grasping/so101_ik.py /workspace/so101_description/urdf/so101.urdf
# IK plugins and self-collision pairs (in ./so101 shell): ros2 launch so101_sim robot_check.launch.py
# gripper config: grasping/so101_gripper/{build_gripper,wizard,finalize}.py, run in the grasping container
```
- `pipeline/config.yaml` applies at once. Python used by the GPU server needs `docker compose -f docker/compose.yaml restart grasping`.
- Judge changes with `./so101 trials`, never by one good run.
- Existing real-arm bridge (Humble, on the host): see `README.md`.
