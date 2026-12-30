# SO101 grasping: working rules

Full brief: `PROJECT_SPEC.md`. Plan: `docs/PLAN.md`. Status, read first: `docs/PROGRESS.md`.

## Conventions
- **Git: never `git add`, `commit` or `push`. The user does all git steps.** (Overrides the spec.)
- Everything new runs in Docker. Install nothing on the host and do not change drivers or global config.
- Read-only: `/opt/isaac-sim/projects/**`, `~/GraspGenX`, `~/graspgen_module*`, `~/META_SAM_builddump`.
- Do not remove or prune existing images, containers or volumes.
- Layout: `docker/` environments, `grasping/` and `perception/` plain Python, `ros2_ws/src/` ROS 2.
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
cp docker/.env.example docker/.env                             # first time only, then edit the paths
docker compose -f docker/compose.yaml build grasping
docker compose -f docker/compose.yaml run --rm grasping        # shell in the container
# upstream scene demo, then open http://localhost:8080
docker compose -f docker/compose.yaml run --rm --service-ports grasping \
  python scripts/demo_scene_pc.py --sample_data_dir assets/sample_data/real_world --scene 00 --gripper_name robotiq_2f_85
# SO101 gripper config: build, wizard (http://localhost:8080), finalize
docker compose -f docker/compose.yaml run --rm grasping python /workspace/grasping/so101_gripper/build_gripper.py
docker compose -f docker/compose.yaml run --rm --service-ports grasping python /workspace/grasping/so101_gripper/wizard.py
docker compose -f docker/compose.yaml run --rm grasping python /workspace/grasping/so101_gripper/finalize.py
# SO101 grasps on the upstream demo scene
docker compose -f docker/compose.yaml run --rm --service-ports grasping python scripts/demo_scene_pc.py \
  --sample_data_dir assets/sample_data/real_world --scene 00 --gripper_name so101 --assets_dir /workspace/grasping/so101_gripper/assets
# Full pipeline: frame + box -> grasps -> viewer at http://localhost:8080 (add --no-view to skip it)
docker compose -f docker/compose.yaml run --rm --service-ports grasping python /workspace/grasping/run_pipeline.py \
  --frame /workspace/data/samples/scene_00 --box 657,530,711,688 --name spray
# Other boxes in scene_00: ketchup 470,545,545,712 | granola 779,322,835,468 | mustard 585,378,654,523
# View an old result: ... grasping python /workspace/grasping/viewer.py /workspace/outputs/<folder>
```
Existing bridge (Humble, on the host): see `README.md`.
