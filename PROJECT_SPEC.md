# SO101 Autonomous Grasping: Classical Pipeline (GraspGen-X + MoveIt Task Constructor)

## 1. Goal
A static RGB-D (stereo) camera sees an unknown object on a table. The system segments it, generates grasps with GraspGen-X for the SO101 gripper, picks a reachable one, plans with MoveIt Task Constructor (MTC), moves the object to a goal and releases it.

This is approach 1 of 3. Reinforcement learning and imitation learning come later, so keep perception, robot description and hardware drivers reusable. Do not build the other two now.

**Current priority:** grasp generation that I can inspect visually. MTC and hardware follow only after I approve it.

## 2. Setup
- Repository: my existing GitHub repo for this project, already cloned in my home directory. You are opened inside it; work only there. Check `git remote -v` and read what is already in it before adding anything. Don't overwrite or restructure existing work without asking. Commit locally; push only when I ask.
- Workstation: Linux, NVIDIA RTX A4000. Detect the OS, driver, CUDA, RAM, disk and ROS yourself.
- Arm: SO101 follower, assembled, Feetech servos.
- Camera: static Stereolabs ZED 2i (confirm with me, including the lens: 2.1 mm or 4 mm). The perception code must take RGB, depth and intrinsics as inputs, so it also runs on saved files. State the depth units and check that depth is aligned to the RGB image used for intrinsics.
- Extrinsics (camera to robot base): not needed to generate grasps, which stay in the camera frame. Required before IK filtering, MTC and hardware. Guide me through calibration in phase 4.
- You run inside the VS Code extension on this workstation.

- No camera or robot is connected yet. Develop and test with saved data from my old project.

### My old project (reference and test data)
PATH: `/opt/isaac-sim/projects/general-perception/pose_estimation`
It took depth from a stereo camera inside isaacsim environment, converted it to a point cloud and segmented objects with a SAM model. I don't remember whether it also produced a per-object point cloud; check the code and tell me.
- Treat it as read-only. Reuse ideas or code only after checking them.
- Copy the test samples you need into this repo's `data/` (keep large files out of git). Record their source, depth units, resolution and intrinsics. If intrinsics or depth are missing, tell me; don't invent them.
- If the path above is still a placeholder, ask me for it.
- do not modify anything in this old project, just use its files and datas.

## Docker (required)
- Everything we build runs in containers: GraspGen-X, segmentation, ROS 2, MoveIt, MTC and drivers. Docker is already installed. Nothing new goes on the host without asking me.
- The goal is to deploy on other machines later: Dockerfiles and compose file in the repo, pinned versions, no hard-coded host paths, weights in mounted volumes.
- CUDA toolkit, cuDNN and Python libraries live in the images. The GPU driver is still the host's, so check that it supports the CUDA version you choose, and that the NVIDIA Container Toolkit works.
- Decide between one image and several (e.g. GPU inference and ROS) and explain why.
- Make viewers usable from the host: Viser through a local port, RViz through display forwarding.
- Don't remove or prune existing images, containers or volumes without asking. Avoid privileged mode unless you can justify it.
- DO not upgrade or degrade global system configurations or versions, thats why we are using docker.

## GraspGen-X may already be installed
Before installing anything, search the workstation: folders, Python environments, Docker images and downloaded weights. Tell me what you found and whether it works. Reuse what is usable (especially weights and images) and install only what is missing.

## Segmentation
- Use a SAM-family model. Starting candidate: SAM 2.1 tiny or small with point or box prompts, because GPU memory is limited. Check what my old project used and compare on my data (quality, VRAM, time) before choosing.
- Pipeline: RGB image -> SAM mask -> apply mask to aligned depth -> object point cloud (remove outliers) -> GraspGen-X. Also keep the scene cloud for collision filtering.
- Keep peak VRAM within the 16 GB shared by all models; run them one after another if needed.

## 3. How to work with me
- I am learning these tools. Explain in plain language.
- You do the work: write the code, run it, test it, fix it. Don't hand me tasks you can do yourself.
- When something needs me (GUI steps such as the gripper wizard, `sudo`, plugging in hardware, calibration), say clearly "MANUAL STEP", why it is needed, the exact numbered steps, what I should see, and how you will check the result. Then wait.
- At the start of each phase, list the manual steps it will need.
- Before each step: say what you will do and why. After it: what happened, the evidence, what is next.
- Keep `docs/PROGRESS.md` (status, decisions, problems, next step) and update it after every step. A new session must be able to resume from it.
- Keep `CLAUDE.md` short: build/run commands, conventions, and the rules in section 4.
- Never report something as working unless you ran it. Label untested items as untested.
- If you are stuck after about 3 attempts, stop and show me the options.
- I am on a limited plan: don't dump long logs or reread large files. Suggest a fresh session at each phase boundary.
- Commit to git after each working step.

## 4. Safety rules
- Never move the real arm, enable torque or write servo settings without my explicit yes for that run.
- First hardware runs: low speed and torque limits, joint limits set, table and camera in the collision scene, me at the power switch.
- Give me any `sudo` command to run myself. Don't change GPU drivers without asking.
- Use a mock or simulated controller for all development.

## 5. Facts to verify (researched Dec 2026, may be stale)
- GraspGen-X: https://github.com/NVlabs/GraspGenX. It documents `uv sync` with Python 3.11+, and has a `docker/` folder. The uv route uses CUDA 13 builds, so check the driver first. Weights download from Hugging Face.
- Custom gripper: `scripts/gripper_config_wizard.py --urdf ... --name so101`. +Z is approach, +X is closing.
- Demos: `scripts/demo_object_pc.py`, `scripts/demo_scene_pc.py` (collision filtering), viewed in Viser.
- ROS 2 references for SO101: https://github.com/adoodevv/so101_ros2 (Jazzy, ros2_control driver, MoveIt config) and https://github.com/ppranav04/so101_manipulation_stack (includes a closed-form IK MoveIt plugin). Both are community repos: read the code and licence before reusing.
- Prefer Ubuntu 24.04 + ROS 2 Jazzy if the machine allows it. If not, tell me the options.
- Keep GraspGen-X's Python environment separate from ROS Python. Connect them through a small service or ROS node with a defined interface.

## 6. Known hard problems (address these explicitly)
1. **The SO101 arm has 5 joints.** Many 6-DOF grasps cannot be reached exactly. Filter candidates by IK and collision, with a stated orientation tolerance. Report how many of N survive. Compare IK solvers; don't assume the default works.
2. **The gripper is asymmetric** (one fixed jaw, one moving jaw). Check the gripper type, base frame, TCP and sweep volumes carefully.
3. **Frames.** Verify GraspGen-X's output frame convention from its source, then test the transform to the URDF gripper frame visually.
4. **Small gripper and low payload.** Measure the usable opening and suggest suitable test objects.
5. **Calibration.** Camera-to-base (hand-eye) calibration is required. Report its error in mm.
6. **Depth quality** on small objects may be poor. Show me the raw cloud before blaming the model.
7. **Mask edges.** Stray depth points at object borders distort grasps. Shrink the mask slightly or filter the cloud, and show before and after.

## 7. Phases
Stop at the end of each phase, show the evidence, and wait for my approval.

| Phase | Work | I approve when I see |
|---|---|---|
| 0 | Check system, Docker, existing GraspGen-X and my old project; write the plan and open questions | Plan and version choices |
| 1 | Docker setup; reuse or install GraspGen-X inside it; run its demo | Demo grasps in the browser, run from the container |
| 2 | SO101 URDF + GraspGen-X gripper config | Gripper model, axes and sweep volumes overlaid correctly (guide me through the wizard) |
| 3 | SAM segmentation on my saved data, then SO101 grasps | **Point cloud with SO101 grasps** |
| 4 | Live camera and calibration (once connected) | Grasps on my real objects, in the robot base frame |
| 5 | MoveIt config, IK filtering, MTC pick and place in simulation | Full task in RViz |
| 6 | Real arm, one stage at a time | Each motion, approved by me |

## 8. Required grasp visualization (phases 3 and 4)
One command opens a viewer showing:
- the scene point cloud in colour, with the target object highlighted
- the SO101 gripper mesh at the top grasps, coloured by score
- reachable and unreachable grasps clearly distinguished (from phase 5, once IK exists)
- controls to step through grasps one at a time, showing score and pose

Also save screenshots and the raw grasps to `outputs/<timestamp>/`. Inspect the screenshots yourself before showing me.

## 9. MTC task (phase 5)
Current state, open gripper, move to pre-grasp, approach, close, attach object, lift, move to place, lower, open, detach, retreat, go home. Feed it the ranked, filtered grasps as candidates, so it can fall back to the next one if planning fails.
