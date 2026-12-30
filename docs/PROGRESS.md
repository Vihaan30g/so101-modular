# Progress

**Status (2026-12-30): the autonomous pipeline runs end to end in Gazebo. Phase 5 is complete as a pipeline, not yet reliable.**
Last measurement: 27 of 36 objects placed in 12 random scenes. Phase 4 (real camera) is postponed by the user; phase 6 (real arm) not started.

Design: [ARCHITECTURE.md](ARCHITECTURE.md). Full history with failures: [PROJECT_LOG.md](PROJECT_LOG.md).

## Next steps, most useful first
1. **Gripping (8 of the 13 failed attempts).** Two patterns, to be confirmed by watching: `./so101 up`, then `./so101 trials 5`.
   - *The motion stops during the grasp, the object moves a few mm* (5). Likely cause, untested: the hand approaches along the wrist's axis, but the
     fixed jaw's face is tilted 10° to it, and the unseen back makes the object look 3 to 4 mm thinner than it is. The fixed jaw then lands on
     the object. Try: approach along the jaw's face, or check the whole approach against a slightly larger object.
   - *The object is lost while lifting* (3). Try: more squeeze (`kSqueeze` in `pick_place_server.cpp`), rubber-like friction, a second look after lifting.
2. **Repeat the full measurement.** The slip test is now skipped when it rejects everything, which solved the one object that had no usable grasp (3 attempts).
   Only that scene was repeated: `./so101 trials 12`.
3. **Real camera (phase 4).** Read the ZED 2i's focal length, calibrate its pose, write it into `cell.yaml`.
4. **Real arm (phase 6).** Bridge on Jazzy as a `ros2_control` driver. Review `allowed_start_tolerance` first.

## Not tested
- Depth noise: the simulated depth is perfect.
- Objects other than two boxes and a can; touching, lying or transparent objects.
- Building everything from nothing on another computer.
- The MoveIt settings on real hardware. The real arm was never moved.

---
# Earlier phases (kept for reference)

## Findings
**Machine.** Ubuntu 22.04.5, Ryzen 9 5950X, 31 GB RAM, 128 GB free disk, ROS 2 Humble, ZED SDK 5.3.1.
RTX A4000 reports **8184 MiB** (host and container), driver 580.159.03. Docker 29.6.0, Compose 5.1.4,
NVIDIA toolkit 1.19.1; GPU access from a container works.

**GraspGenX.** `~/GraspGenX` has source, environment and checkpoints. Ran on the host environment with
`so101_gripper` on one sample object: 250 grasps, 1.15 s diffusion inference, 8.4 s in total including loading,
GPU total 539 -> 1706 MiB. This proves it runs, not that the grasps are correct. Not yet run in a container.
Docker images `graspgen*` are the older GraspGen (PyTorch 2.1, CUDA 12.1), not GraspGenX.

**Existing SO101 gripper config** (from `~/graspgen_module`, no licence file found): not trusted yet.
- `symmetric: true`, though one jaw is fixed. In the source this flag is used in the metrics code.
- `parallel_2f`, though the jaw rotates (`revolute_2f` exists).
- Approach axis is tilted 38 degrees from the URDF finger direction. May be deliberate; check visually.
- Opens to the full 1.745 rad, where the jaw tip has swung far back from the fixed tip.

**Old project** (`pose_estimation`). No SAM: it merges 6 views, removes the plane and clusters. It did
produce a per-object cloud, `outputs/object.pcd` (4239 points). SAM 2.1 large, prompted by Grounding DINO
boxes, is in the sibling `general-perception/ros2_ws/src/sam`.

**Test data.** 6 simulated views of one cracker box, 1280x720. Depth is float32 metres along the optical
axis, same resolution as RGB. fx = fy = 1466.00, cx = 640, cy = 360, derived from the projection matrix;
camera poses included. Views agree to 0.4-1.0 mm (median). Isaac's own `pointcloud_*.npy` are empty.
Fused box: 72 x 164 x 209 mm. **Its thinnest side exceeds the estimated 68 mm maximum gap.**

**Other weights.** SAM 3.1 (3.5 GB) in `~/META_SAM_builddump`. No SAM 2.1 weights found in the searched folders.

**Community repos.** `so101_ros2`: BSD-3. `so101_manipulation_stack`: Apache-2.0; at commit `423682c` it
has a Python IK reference and uses KDL. The closed-form MoveIt plugin named in the spec is not there.

## Phase 1 results
Image `so101/grasping:0.1` (11.4 GB before the compiler layer). Demos ran in the container with `robotiq_2f_85`,
not yet with the SO101 gripper.
- Object demo: 78 grasps on one object, scores 0.70-0.87. It ignores the table; its top grasp came from below.
- Scene demo, scene 00: collision filter left grasps on 7 of 8 objects; `obj_7` lost all 19. Total GPU use was
  5.1 GB of 8 GB with the demo loaded. One surviving grasp sits on stray edge points, away from its object.
- Screenshots: `outputs/20261230_084901_phase1_demo/`.

Problems fixed: Git LFS files must be pulled (otherwise they are text pointers); PyTorch's Triton kernels need
`g++` at run time. `~/GraspGenX/ext/gripper_descriptions` has 64 unfilled pointer files, so a copy at the pinned
revision is in `data/models/gripper_descriptions` (only `robotiq_2f_85` meshes pulled).

## Phase 2 results so far
Files: `grasping/so101_gripper/` (`build_gripper.py`, `wizard.py`, `finalize.py`). A full wizard run was tested by script.
- **Frame.** `grasp_frame` is a new root link: +Z approach, tilted 10 degrees so the fixed jaw's face is parallel to it;
  +X from fixed to moving jaw. `T_cam_gripperlink = T_cam_grasp @ T_grasp_gripperlink` (saved as JSON). Matches the
  full robot URDF to 4e-9 m over 20 random poses.
- **Open pose is 0.70 rad**, not the joint limit of 1.745, where the jaws no longer face each other. Gap at the tips is
  about 68 mm at 0.7 rad and 54 mm at 0.5 rad. Suggested object width: 15-55 mm (geometry only, not tested on hardware).
- **Origin set 50 mm behind the wrist.** The model expects fingertips 120-180 mm from the origin. Share of
  usable grasps in the top 50 went from 9% to 58% on the tuning views.
- **Check on unseen views and seeds:** chosen 52% / 46%, off-centre half-open box 32% / 41%, old config 20% / 21%.
  This is a geometric test on 7 simulated shapes (jaw contact, collision with object and table), not physics.
  Weak case: a 30 mm cylinder lying flat, 7-12%. Evidence: `outputs/20261230_phase2_config_comparison/`.
- **The half-open box is centred on purpose**, although the real gap moves about 13 mm towards the fixed jaw.
  Phase 3 must therefore shift each grasp along X so the fixed jaw starts next to the object (about 11 mm on average).
- **Traps:** the wizard writes no `coll_mesh.obj`, and GraspGen-X then silently uses a 1 cm box.

- **User completed the wizard.** Saved open box is 58 mm wide instead of 60; retested, no difference (51.9% / 51.6%).
- **Box nearer the tips** (user's idea): +5 mm ties, +10 mm is slightly worse and leaves less finger on the object, but
  helps small, low objects. Jaw angle at contact: median 2-4 degrees, about 16-17 for the widest.
- **SO101 on demo scene 00:** grasps left on 7 of 8 objects after collision filtering; `obj_7` lost all 16. The
  fixed-jaw shift is not applied there yet. Screenshots: `outputs/20261230_094911_phase2_so101_scene/`.
- GraspGen-X warns that `points.json`, `tsdf.npy` and a VAE file are missing. This model does not use them.

Corrections to phase 0: the released model does not use `type` or `symmetric` when generating grasps, and 68 mm is not
the mechanical maximum opening. The 72 mm cracker box is still beyond the suggested range.

## Phase 3 results
These parts are now stages 3 to 5 of `./so101 run`. Image is now `so101/grasping:0.2`; SAM has its own environment there, `/opt/venv-sam`.
- **SAM 2.1, 16 objects:** box prompt mean IoU 0.82 tiny, 0.81 small, 0.83 large; single click only 0.53, 0.57, 0.62
  (it often picks the label). Tiny + box chosen: 522 MB, 77 ms. The reference masks are only approximate.
- **Cloud cleaning:** shrink mask 3 px, drop depth jumps, trim 8 mm above the table, keep connected pieces. Plot:
  `outputs/phase3_cloud_before_after.png`. Mustard still has a few stray points behind it.
- **Usable grasps of 450 (scene 00):** spray 104, ketchup 57, granola 125, mustard 35. Usable = fixed jaw shifted to 5 mm
  from the object, width 8-55 mm, no contact with table, scene or object. Verified separately: no measured point
  lies inside the gripper.
- **"Far side unseen":** grasps closing within 60 degrees of the viewing direction are rejected, because one camera
  cannot see the object's back, so the width would be too small.
- **Not checked yet:** arm reach (phase 5), the path to the grasp, physical slip, areas hidden from the camera.

## Decisions
- The user does all git steps.
- Separate containers for GraspGen-X and ROS 2 (user confirmed).
- Three images; reuse the existing checkpoints read-only; do not reuse the old GraspGen images.
- Do not use the old project's data; the two GraspGen-X scenes are the test data (user, 2026-12-30).
- SAM shares the grasping container, in its own Python environment (user, 2026-12-30).
- Test data: GraspGenX's two bundled real scenes may be added (user, 2026-12-30). They have RGB, depth in
  metres, intrinsics and object masks.
- Camera is a ZED 2i (user).
- ROS 2 Jazzy in the container (user, 2026-12-30). The host's Humble stays untouched.
- The repo's folder structure may be changed to suit this work (user, 2026-12-30).

## Open questions
1. ZED 2i lens (2.1 mm or 4 mm): user does not remember. Read the focal length from the SDK when the camera
   is connected; check it before fixing the camera mount distance.
