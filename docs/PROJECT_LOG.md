# Project log: what was done, tried, and changed

In order, from the first look at the machine to the autonomous pipeline in simulation. All of it happened on 2026-12-30.
Each entry says what was tried, what happened, and what was done instead. Marks: ✅ worked · ❌ failed · 🔁 replaced by something better.

The current design is in [ARCHITECTURE.md](ARCHITECTURE.md), the open problems in [PROGRESS.md](PROGRESS.md).

## Summary

| Phase | Result |
|---|---|
| 0 Check the machine, plan | Two containers: one for the GPU models, one for ROS |
| 1 GraspGen-X in Docker | Demo grasps in the browser |
| 2 SO101 gripper for GraspGen-X | Own configuration, checked against other options |
| 3 Segmentation and grasps on saved images | 35 to 125 usable grasps on each of 4 objects |
| 4 Real camera and calibration | **Skipped for now**: simulation first (user decision) |
| 5 Gazebo, MoveIt, MTC, autonomous run | Works end to end; 27 of 36 objects placed in random scenes |
| 6 Real arm | Not started. The real arm was never moved |

## Phase 0: look before building

- The graphics card reports **8 GB**, not the 16 GB assumed in the brief. Everything after this was sized for 8 GB.
- GraspGen-X and its 3.2 GB of weights were already on the machine. ✅ Reused, read-only.
- An older SO101 gripper configuration existed. 🔁 Not trusted: its approach direction was tilted 38° from the fingers, and it opened the jaw so
  far that the tips no longer faced each other. Rebuilt in phase 2.
- The old project's object was 72 mm wide, too big for this gripper. 🔁 GraspGen-X's two bundled real scenes became the test data.
- ROS 2 Humble (installed) or Jazzy? Jazzy was chosen, inside a container, for its newer MTC. The host stays on Humble.
- One container or two? One reason first given for two, conflicting Python versions, turned out to be overstated: both use 3.12. The better
  reasons remain: the ROS image stays small, and neither side can break the other. SAM got its own Python environment inside the GPU container.

## Phase 1: GraspGen-X in Docker

| Problem | Cause | Fix |
|---|---|---|
| ❌ Demo could not read `depth.npy` | Large files were Git LFS text pointers | Download them while building the image |
| ❌ "Failed to find C compiler" | PyTorch compiles some code when it runs | Added `g++` |
| ❌ Gripper missing in the viewer | The local gripper folder held 64 unfilled pointers | Own copy at a fixed version |

✅ Object and scene demos ran with the standard Robotiq gripper.

## Phase 2: teaching GraspGen-X the SO101 gripper

GraspGen-X sees a gripper only as two boxes: the space between the jaws when open, and when half open.

- ❌ First frame, at the wrist: only 9 % of the top 50 grasps were usable. The model expects fingertips 120 to 180 mm from the origin.
  ✅ Moving the origin 50 mm back gave 58 %.
- ✅ The approach axis is tilted 10°, so that it runs along the fixed jaw's face.
- ✅ Opening limited to 0.70 rad (about 68 mm). The joint can open further, but then the jaws do not face each other.
- Boxes compared on unseen views: chosen one 52 % and 46 % usable, off-centre 32 % and 41 %, old configuration 20 % and 21 %.
- A test once reported 0 % because it still used the old frame. The test was wrong, not the configuration.
- User idea, gripping nearer the tips: +5 mm made no difference, +10 mm was slightly worse. Not changed.
- Correction: `type` and `symmetric` in the configuration were first thought to matter. The released model does not use them for generating.

## Phase 3: from a photo to grasps

- **Segmentation.** SAM 2.1 tiny, small and large were compared on 16 objects. With a box they were equally good (0.82, 0.81, 0.83 overlap). With
  one click all were poor (0.53 to 0.62), often picking only the label. ✅ Tiny with a box.
- **Cleaning the cloud.** ❌ First version left strips of table. ❌ Second version deleted the top of the granola box. ✅ Third version keeps pieces
  that are connected in a chain.
- **Checking grasps.** ❌ An independent check found 8 object points inside the gripper in one accepted grasp. ✅ Added a test for points inside
  the solid gripper.
- ✅ Grasps that close along the viewing direction are rejected: one camera cannot see the back, so the width would be a guess.
- User feedback: grasps look good.

## Phase 5: autonomous pick and place in simulation

### Design
- **Before:** every request loaded the models again, about 20 s. **Now:** one server keeps SAM and GraspGen-X loaded. An object needs about 0.65 s
  of model time, and both fit in one process.
- 🔁 `run_pipeline.py` from phase 3 was replaced by `pipeline/`, where each stage writes its own folder and can be repeated alone.
- Collision checking took 5.4 s, more than the networks. ✅ Reading the gripper once and looking only at nearby points: 1.2 s, same results.
- Cloud cleaning took 1.5 s on half a million points. ✅ Thinning the scene to 3 mm: 0.3 s.

### Building it

| Tried | What happened | Done instead |
|---|---|---|
| CAD meshes for collisions | 370,000 triangles, too slow | Convex pieces: about 16,000 triangles, jaw gap within 1.5 mm (measured on a first version with 8,000) |
| TRAC-IK as solver | 100 % solved, but 20 ms each in the mode used | KDL: 99.2 % in 0.26 ms. pick_ik: 99.3 % in 3.6 ms |
| First home pose | The camera saw the gripper as a fourth "object" | Arm waits upright and back, outside the view |
| Limit of 15° for turning a grasp to fit the arm | 3 usable grasps of 900 | Up to 45°, then scored again by GraspGen-X: 22 usable |
| Object shapes resting exactly on the table | MoveIt: "colliding with table" | 1 mm gap |
| First execution | Controller refused: final speed 0.0006 rad/s, not 0 | Allowed; it is rounding |
| Fast image delivery | Now and then a capture timed out | Reliable delivery: 15 of 15, about 0.4 s |

✅ **First complete autonomous pick and place**, held by simulated friction only.

### Making it reliable

The three objects in the hand-made scene then worked 3 out of 3. Random scenes showed how little that meant.

1. ❌ **An already placed box was knocked over.** The plan assumed fully closed jaws, but on an object they stay about 3 cm wider. ✅ Own MTC stage that
   closes until contact, and an 8 mm margin around other objects.
2. ❌ **First random scenes: 4 of 9 objects placed.** Objects were lost when lifting.
   - First guess: the arm swings too fast. Slowed down. ❌ It did not help.
   - Second guess: contact calculation in the physics engine. The `bullet` option was compared with `ode`. ❌ `bullet` was less reliable, and one object
     flew out of the world. Kept `ode`.
   - ✅ **Real cause:** the fixed jaw starts beside the object, so the moving jaw first pushes the object across that gap. The commanded squeeze was
     used up by the push, and hardly any grip was left. This was a mistake in the new closing stage, made worse by widening the gap from 5 to 7 mm.
     After the fix: 15 of 18 placed. Before it: 2 of 9 in the one simulator whose count was kept.
3. ❌ **The round can slipped when gripped off-centre.** Test for the angle between jaw and surface added.
   - ❌ First version used the visible points' surface direction and rejected every grasp: the outermost points often belong to the top.
   - ✅ Second version tests against the solid shape built from the points. Grasps centred on the object were added to keep enough choice.
   - ❌ The last check before finishing showed that this test rejected every grasp in the phase 3 photo: a bottle seen only from the front looks thin. ✅ If
     it rejects everything, it is skipped, and the report says so. The photo then gave 445 usable grasps.
4. ❌ **"No IK found" for grasps marked reachable.** Two causes:
   - The solver demanded more precision than the URDF has (it stores π/2 as 1.5708). ✅ Tolerance 0.1 mm.
   - **A bug in our reach calculation.** It repeated a correction that often did not settle, so poses were off by up to 45°. The self-test missed it,
     because it only tested poses that were reachable to begin with. ✅ Replaced by a proper search, `ik()` checks its own answer, and the
     self-test covers this case. Since then the pick part of the plans that were inspected had no failures.
5. ❌ **No plan for putting things down.** Only four fixed places, some out of reach. 🔁 Then a grid; still often no reachable place, because a held object keeps its
   tilt. 🔁 Now also places at the same distance from the base as the object had: the arm only has to turn.
6. ❌ **One failure caused the next ones.** An arm stuck over the table was detected as an object. ✅ Every run first checks that the arm is home, and
   `./so101 home` recovers it.
7. ❌ The runner once lost its ROS connection for good. ✅ Its listening thread now survives errors.

### Measured in random scenes

Three objects per scene, scored with the simulator's true positions. Same random seeds in each round.

| Round | Placed | What the failures were |
|---|---|---|
| First random scenes | 4 of 9 | mostly lost while lifting |
| Squeeze fixed | 15 of 18 | can slipping, some plans |
| + square contacts, IK tolerance | 22 of 27 | mostly planning |
| + exact reach, grid of places | 19 of 27 | planning the placing, two lost grips |
| + places at equal distance (current) | 27 of 36 | 13 failed attempts: 5 stopped while gripping or lifting, 3 lost the object, 5 had no plan (3 of them the same object) |

After this last round the slip test was changed as described in point 3. Only one scene was repeated with it: the one whose juice box had no usable grasp three
times. It now placed 3 of 3. The full measurement was not repeated.

The rounds from 15 of 18 onwards are too close, and too small, to call one better than another. What did change is the kind of failure.

A measuring mistake to know about: during the `ode`/`bullet` comparison, two simulators with the same seed wrote to the same results file. Those files are not
reliable; the numbers above come from the printed totals. File names now include the container.

## What we would do differently

1. **Random trials from the first day.** A hand-made scene hid almost every problem.
2. **Test calculations with difficult input**, not only with input that must work.
3. **Record what the object does before guessing.** The grip problem took two wrong guesses, and the recording showed the way.
4. **Read the first failing line in the MTC table.** It named the cause almost every time.

## Decisions by the user

Git is done by the user alone · Jazzy in a container · two containers, SAM in the GPU one · no data from the old project · camera is a ZED 2i · simulation in Gazebo
before any hardware · remaining slipping is dealt with later.
