# ROS 2 Jazzy: Gazebo Harmonic (simulation), MoveIt 2, MoveIt Task Constructor, RViz. No PyTorch here.
# Code is not copied in: compose mounts ros2_ws/src and the workspace is built inside the container.
FROM ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363

# Split in two layers so that changing the small one does not download the big one again.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-moveit ros-jazzy-moveit-task-constructor-core ros-jazzy-moveit-task-constructor-capabilities \
        ros-jazzy-moveit-task-constructor-visualization ros-jazzy-rviz2 ros-jazzy-xacro \
        ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-ros2controlcli \
        ros-jazzy-trac-ik-kinematics-plugin ros-jazzy-pick-ik ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-pil python3-scipy python3-pytest libgl1-mesa-dri libegl1 mesa-utils ccache \
    && rm -rf /var/lib/apt/lists/* \
    && dpkg-query -W 'ros-jazzy-moveit*' 'ros-jazzy-*gz*' 'ros-jazzy-*control*' > /opt/ros_versions.txt

COPY docker/ros/entrypoint.sh /entrypoint.sh
# HOME is writable for any user id, because compose runs the container as the host user.
ENV HOME=/tmp RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
