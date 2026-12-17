# archive/

Earlier iterations of the SO-101 stack, kept for reference. **Nothing here is built or maintained.**
Everything is outside `ros2_ws/`, so colcon never sees it (`COLCON_IGNORE` is an extra safeguard).

| package | what it was | likely future |
|---|---|---|
| `so101_position_control`, `so101_velocity_control` | first-generation bridges (one TCP server + one ROS node per control mode) | superseded by `ros2_ws/src/so101_bridge` |
| `so101_bringup`, `so101_msgs` | Cartesian-servo prototype (safety gate, TCP bridge, Cartesian controller) and its messages | reference only |
| `so101_kinematics` | Pinocchio-based kinematics | basis for the custom IK |
| `so101_moveit_pkg` | MoveIt 2 config (Setup Assistant output) | basis for the MoveIt 2 config |
| `so101_mtc` | MoveIt Task Constructor pick-and-place demo | reference for task-level planning |
| `so101_input_keyboard` | keyboard teleop | reference only |

To reuse a package: copy it into `ros2_ws/src/`, update it to the current interfaces
(`/so101/command/{position,velocity}`, see the [bridge design](../docs/bridge_design.md)) and build it there.

Do not run the old bridges next to `so101_bridge`: they would fight over the same serial port.
