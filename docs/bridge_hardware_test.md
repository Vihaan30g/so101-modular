# SO-101 Real-Hardware Test Plan

Stop immediately if a joint moves unexpectedly. Support the arm, keep people and obstacles clear,
and use only low speeds. Software limits do not replace an emergency stop.

1. Prepare the workstation and confirm serial access:
   ```bash
   groups
   lerobot-find-port
   ls -l /dev/ttyACM*
   ```
   Confirm the user is in `dialout` (`groups` includes `dialout`). If not:
   `sudo usermod -aG dialout $USER`, then log out and back in.
   Set the printed port in `ros2_ws/src/so101_bridge/config/server.yaml` if it is not `/dev/ttyACM0`.
   Do not open the port while running this plan from any other process.

2. Support the arm and start the server alone with the real LeRobot environment:
   ```bash
   cd ~/so101-modular/ros2_ws
   $HOME/miniforge3/envs/lerobot/bin/python src/so101_bridge/scripts/so101_server.py \
     --config src/so101_bridge/config/server.yaml
   ```
   This server is for a real arm only. Confirm it reports the hard limit, soft limit, and current limit
   table for all six joints, and that no calibration or register error is printed. Leave this terminal running.

3. In a second terminal, start the ROS node:
   ```bash
   cd ~/so101-modular       # repo root
   tools/ros_shell.sh -- ros2 launch so101_bridge bridge.launch.py \
     server_python:=$HOME/miniforge3/envs/lerobot/bin/python
   ```
   This launch starts the server itself if `start_server:=true` is used; for this plan keep one server alone
   in step 2 and start the node without `start_server`.

4. Verify the physical joint zero against the URDF:
   ```bash
   tools/ros_shell.sh -- ros2 service call /so101/set_mode so101_bridge/srv/SetMode "{mode: position}"
   tools/ros_shell.sh -- ros2 topic pub --once /so101/command/position sensor_msgs/msg/JointState \
     "{name: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper], position: [0, 0, 0, 0, 0, 0]}"
   ```
   Confirm shoulder_pan/lift/elbow/wrist/flex-roll are at their URDF zero and the gripper is at its calibrated
   neutral mapping. Stop and inspect if any joint differs significantly.

5. Run tiny position moves only, one joint at a time and below 0.1 rad:
   ```bash
   tools/ros_shell.sh -- ros2 topic pub --once /so101/command/position sensor_msgs/msg/JointState \
     "{name: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper], position: [0.05, 0, 0, 0, 0, 0]}"
   ```
   Repeat with small safe values in the other joints. Return all six to zero before the next step.

6. Test velocity control at low speed:
   ```bash
   tools/ros_shell.sh -- ros2 service call /so101/set_mode so101_bridge/srv/SetMode "{mode: velocity}"
   tools/ros_shell.sh -- ros2 topic pub --once /so101/command/velocity sensor_msgs/msg/JointState \
     "{name: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper], velocity: [0.1, 0, 0, 0, 0, 0]}"
   ```
   Confirm the shoulder pan moves slowly. Send a zero velocity command to stop:
   ```bash
   tools/ros_shell.sh -- ros2 topic pub --once /so101/command/velocity sensor_msgs/msg/JointState \
     "{name: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper], velocity: [0, 0, 0, 0, 0, 0]}"
   ```

7. Approach one soft limit at low speed, e.g. outward at 0.05 rad/s, with the joint clear:
   ```bash
   tools/ros_shell.sh -- ros2 topic pub --once /so101/command/velocity sensor_msgs/msg/JointState \
     "{name: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper], velocity: [0.05, 0, 0, 0, 0, 0]}"
   ```
   Confirm `/so101/status` sets the shoulder_pan soft-limit mask bit and motion stops at the printed soft limit.
   Send zero velocity immediately afterward.

8. Measure current at rest, moving, and gripping:
   ```bash
   tools/ros_shell.sh -- ros2 topic echo /so101/actual_joint_states --field effort
   ```
   Record current in amperes for rest, a normal move, and a gentle gripper hold. The same command can be run
   repeatedly. The initial `current_limit_ma` is 2000 mA (2 A) for every joint. Optionally set it lower
   after comfortable margins are determined from normal observed peaks.

9. Do one gentle deliberate over-current test only with a firm, understood stop point and the arm clear:
   - Hold one low-load motion or gently resist the gripper.
   - Confirm `/so101/status` changes to `over-current: motion stopped, torque limited`.
   - Remove the cause, verify motion stopped, then call `/so101/reset_fault`.
   - If current remains high after escalation, confirm torque disables and the arm goes limp.
   Stop and end the test if the arm jerks or heat rises.

10. Shut down in this order:
    ```bash
    tools/ros_shell.sh -- ros2 node list
    # Press Ctrl-C in the ROS terminal, then press Ctrl-C in the server terminal.
    # If a process hangs, terminate it by exact PID:
    # kill -9 <bridge_node_pid>
    # kill -9 <so101_server_pid>
    ss -ltn | grep 50010
    ls -l /dev/ttyACM*
    ```
    Confirm port 50010 has no listener and the same `/dev/ttyACM*` serial device is available immediately
    to another process. If any process or listener remains, stop only its exact PID and verify again.
